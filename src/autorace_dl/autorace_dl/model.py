"""U-Net with a ResNet encoder (pretrained on ImageNet) for lane-line segmentation.

Encoder: torchvision ResNet-18 / 34 without its classifier. Its feature maps at 1/2 (conv1),
1/4 (layer1), 1/8 (layer2), 1/16 (layer3) and 1/32 (layer4) of the input size.
Decoder: 5 blocks; each upsamples x2 (bilinear), concatenates the encoder map of the same size
(skip connection; none at full size) and applies two 3x3 conv + BN + ReLU.
Head: 1x1 conv to the class scores (logits) of background, white_line, yellow_line.
For a 3 x 128 x 320 input: 512 x 4 x 10 at the bottleneck, 3 x 128 x 320 logits. Input height and
width must be multiples of 32.
"""
import torch
from torch import nn
import torch.nn.functional as F
import torchvision

NUM_CLASSES = 3
DECODER = (256, 128, 64, 32, 16)
ENCODERS = {  # name: (constructor, ImageNet weights, channels of conv1, layer1..layer4)
    'resnet18': (torchvision.models.resnet18, 'ResNet18_Weights', (64, 64, 128, 256, 512)),
    'resnet34': (torchvision.models.resnet34, 'ResNet34_Weights', (64, 64, 128, 256, 512)),
}


def conv_bn_relu(cin, cout):
    """3x3 convolution, batch normalisation, ReLU."""
    return [nn.Conv2d(cin, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout),
            nn.ReLU(inplace=True)]


class DecoderBlock(nn.Module):
    """Upsample x2, concatenate the skip (if any), two 3x3 conv + BN + ReLU."""

    def __init__(self, cin, cskip, cout):
        super().__init__()
        self.convs = nn.Sequential(*conv_bn_relu(cin + cskip, cout), *conv_bn_relu(cout, cout))

    def forward(self, x, skip=None):
        x = F.interpolate(x, scale_factor=2, mode='bilinear', align_corners=False)
        if skip is not None:
            x = torch.cat([x, skip], dim=1)
        return self.convs(x)


class LaneUNet(nn.Module):
    """U-Net, ResNet encoder; forward returns the logits N x 3 x H x W."""

    def __init__(self, encoder='resnet18', pretrained=True):
        super().__init__()
        build, weights, ch = ENCODERS[encoder]
        resnet = build(weights=getattr(torchvision.models, weights).IMAGENET1K_V1
                       if pretrained else None)
        self.stem = nn.Sequential(resnet.conv1, resnet.bn1, resnet.relu)   # 1/2
        self.pool = resnet.maxpool
        self.layers = nn.ModuleList([resnet.layer1, resnet.layer2, resnet.layer3, resnet.layer4])
        skips = [ch[3], ch[2], ch[1], ch[0], 0]          # layer3, layer2, layer1, conv1, none
        cin = [ch[4]] + list(DECODER[:-1])
        self.decoder = nn.ModuleList([DecoderBlock(i, s, o)
                                      for i, s, o in zip(cin, skips, DECODER)])
        self.head = nn.Conv2d(DECODER[-1], NUM_CLASSES, 1)

    def encoder_parameters(self):
        """Weights of the pretrained encoder (lower learning rate)."""
        return [p for m in (self.stem, self.layers) for p in m.parameters()]

    def decoder_parameters(self):
        """Weights of the new decoder and head."""
        return [p for m in (self.decoder, self.head) for p in m.parameters()]

    def forward(self, x):
        f0 = self.stem(x)                       # 1/2
        feats = [f0]
        y = self.pool(f0)
        for layer in self.layers:               # 1/4, 1/8, 1/16, 1/32
            y = layer(y)
            feats.append(y)
        y = feats[4]
        for block, skip in zip(self.decoder, [feats[3], feats[2], feats[1], feats[0], None]):
            y = block(y, skip)
        return self.head(y)
