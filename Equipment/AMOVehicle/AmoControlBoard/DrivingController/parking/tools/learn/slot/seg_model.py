"""tools/learn/slot/seg_model.py - 선 픽셀 구분 모델 (작은 U-Net) 과 정답 없음을 뺀 손실

역할: 입력 = 위에서 본 바닥 그림 2 채널 (회색 0~1, 가려짐 0/1), 출력 = 칸마다 선일 점수 (logit). 층마다 격자를
      반으로 줄였다가 (넓은 범위를 봄: 물체 무늬 대 선) 다시 키우며 같은 크기의 앞 층을 붙인다 (선 위치 정확).
      입력 크기는 2^(층 수 - 1) 의 배수 (seg_data.to_input 이 채움).
실행: 라이브러리 (seg_train.py, seg_eval.py, test_seg.py)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import torch  # 모델
from torch import nn  # 층
from torch.nn import functional as F  # 손실, 크기 바꾸기


def block(cin, cout):
    """Return two 3x3 conv + batch norm + ReLU layers."""
    return nn.Sequential(
        nn.Conv2d(cin, cout, 3, padding=1, bias=False),
        nn.BatchNorm2d(cout),
        nn.ReLU(inplace=True),
        nn.Conv2d(cout, cout, 3, padding=1, bias=False),
        nn.BatchNorm2d(cout),
        nn.ReLU(inplace=True),
    )


class SegNet(nn.Module):
    """Small U-Net: widths = channels per level (cfg train.widths)."""

    def __init__(self, widths, cin=2):
        super().__init__()
        ins = [cin, *widths[:-1]]
        self.down = nn.ModuleList(block(a, b) for a, b in zip(ins, widths, strict=True))
        self.up = nn.ModuleList(
            block(widths[k + 1] + widths[k], widths[k]) for k in range(len(widths) - 1)
        )
        self.head = nn.Conv2d(widths[0], 1, 1)

    def forward(self, x):
        skips = []
        for k, layer in enumerate(self.down):
            x = layer(x if k == 0 else F.max_pool2d(x, 2))
            skips.append(x)
        for k in reversed(range(len(self.up))):
            x = F.interpolate(x, scale_factor=2, mode='nearest')
            x = self.up[k](torch.cat([x, skips[k]], dim=1))
        return self.head(x)[:, 0]


def multiple(widths):
    """Return the size multiple the input must have (one halving per level)."""
    return 2 ** (len(widths) - 1)


def masked_loss(logits, label, ignore, pos_weight):
    """Return the mean weighted BCE over cells whose label is not ignore."""
    keep = label != ignore
    target = (label == 1).float()
    w = torch.where(target > 0, pos_weight, 1.0) * keep
    loss = F.binary_cross_entropy_with_logits(logits, target, reduction='none')
    return (loss * w).sum() / w.sum().clamp(min=1.0)
