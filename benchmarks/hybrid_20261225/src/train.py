"""Optional offline fine-tuning for the wide-view tape mask. CPU only."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

os.environ["CUDA_VISIBLE_DEVICES"] = "-1"
import cv2
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from torch.utils.data import DataLoader, Dataset
from perception.turn_preview import TurnPreview
from perception.unet_tape import INPUT_SIZE


def conv_block(source, target):
    return nn.Sequential(nn.Conv2d(source, target, 3, padding=1, bias=False), nn.BatchNorm2d(target),
                         nn.ReLU(inplace=True), nn.Conv2d(target, target, 3, padding=1, bias=False),
                         nn.BatchNorm2d(target), nn.ReLU(inplace=True))


class SmallUnet(nn.Module):
    def __init__(self):
        super().__init__()
        self.shallow = conv_block(3, 12)
        self.middle = conv_block(12, 24)
        self.deep = conv_block(24, 40)
        self.base = conv_block(40, 64)
        self.up_deep = conv_block(104, 40)
        self.up_middle = conv_block(64, 24)
        self.up_shallow = conv_block(36, 12)
        self.output = nn.Conv2d(12, 1, 1)

    def forward(self, image):
        shallow = self.shallow(image)
        middle = self.middle(F.max_pool2d(shallow, 2))
        deep = self.deep(F.max_pool2d(middle, 2))
        base = self.base(F.max_pool2d(deep, 2))
        up_deep = self.up_deep(torch.cat((F.interpolate(base, scale_factor=2, mode='nearest'), deep), 1))
        up_middle = self.up_middle(torch.cat((F.interpolate(up_deep, scale_factor=2, mode='nearest'), middle), 1))
        up_shallow = self.up_shallow(torch.cat((F.interpolate(up_middle, scale_factor=2, mode='nearest'), shallow), 1))
        return self.output(up_shallow)


class TapePairs(Dataset):
    def __init__(self, root, split, geometry, seen):
        self.items = []
        self.geom = geometry
        for image in sorted((root / split / "images").glob("*.png")):
            mask = root / split / "masks" / image.name
            frame = cv2.imread(str(image))
            target = cv2.imread(str(mask), 0)
            if frame is None or frame.shape != (360, 640, 3):
                raise ValueError(f"Expected 640 x 360 RGB image: {image}")
            if target is None or target.shape != (360, 640) or not np.isin(target, [0, 255]).all():
                raise ValueError(f"Expected binary 0/255 grayscale mask: {mask}")
            digest = hashlib.sha256(frame).hexdigest()
            if digest in seen:
                raise ValueError(f"Duplicate decoded frame: {image} and {seen[digest]}")
            seen[digest] = image
            self.items.append((image, mask))
        if not self.items:
            raise ValueError(f"No PNG pairs in {split}")

    def __len__(self):
        return len(self.items)

    def project(self, image, interpolation):
        view = self.geom.warp(image, interpolation)
        view[~self.geom.visible] = 0
        return cv2.resize(view, INPUT_SIZE, interpolation=cv2.INTER_AREA)

    def __getitem__(self, i):
        photo, mask = self.items[i]
        rgb = self.project(cv2.imread(str(photo)), cv2.INTER_LINEAR)
        binary = self.project(cv2.imread(str(mask), 0), cv2.INTER_NEAREST)
        tensor = cv2.dnn.blobFromImage(rgb, 1 / 255., swapRB=True)[0]
        return torch.from_numpy(tensor), torch.from_numpy((binary >= 100)[None]).float()


def loss_for_epoch(net, loader, optimizer=None):
    net.train(optimizer is not None)
    total = 0.0
    for x, y in loader:
        if optimizer is not None:
            optimizer.zero_grad(set_to_none=True)
        with torch.set_grad_enabled(optimizer is not None):
            logits = net(x)
            p = torch.sigmoid(logits)
            dice = (2 * (p*y).sum((1, 2, 3)) + 1) / ((p+y).sum((1, 2, 3)) + 1)
            loss = F.binary_cross_entropy_with_logits(logits, y, pos_weight=x.new_tensor(4.0)) + 1 - dice.mean()
            if not torch.isfinite(loss):
                raise ValueError("Nonfinite loss")
            if optimizer is not None:
                loss.backward()
                optimizer.step()
        total += loss.item() * len(x)
    return total / len(loader.dataset)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("data", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--init", type=Path, help="trusted SmallUnet state dict, not ONNX")
    ap.add_argument("--epochs", type=int, default=10)
    ap.add_argument("--batch", type=int, default=12)
    ap.add_argument("--lr", type=float, default=0.0002)
    a = ap.parse_args()
    if min(a.epochs, a.batch, a.lr) <= 0:
        ap.error("epochs, batch and learning rate must be positive")
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    torch.manual_seed(20261225)
    geom = TurnPreview(full_width=True).geometry
    seen = {}
    train, val = [TapePairs(a.data, split, geom, seen) for split in ("train", "val")]
    train_loader = DataLoader(train, batch_size=a.batch, shuffle=True)
    val_loader = DataLoader(val, batch_size=a.batch)
    net = SmallUnet()
    if a.init:
        net.load_state_dict(torch.load(a.init, map_location="cpu", weights_only=True))
    a.output.mkdir(parents=True, exist_ok=False)
    best = float("inf")
    model = a.output / "best.pt"
    optim = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=0.0008)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optim, a.epochs, eta_min=a.lr * .13)
    with (a.output/"loss.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["epoch", "train", "validation"])
        for i in range(a.epochs):
            train_loss = loss_for_epoch(net, train_loader, optim)
            val_loss = loss_for_epoch(net, val_loader)
            writer.writerow([i+1, train_loss, val_loss])
            print(i+1, train_loss, val_loss, flush=True)
            if val_loss < best:
                best = val_loss
                torch.save(net.state_dict(), model)
            schedule.step()
    net.load_state_dict(torch.load(model, map_location="cpu", weights_only=True))
    net.eval()
    x = val[0][0][None]
    candidate = a.output / "candidate.onnx"
    torch.onnx.export(net, x, str(candidate), opset_version=12, dynamo=False,
                      input_names=["rgb"], output_names=["logits"])
    check = cv2.dnn.readNetFromONNX(str(candidate))
    check.setInput(x.numpy())
    delta = float(np.abs(check.forward() - net(x).detach().numpy()).max())
    if not np.isfinite(delta) or delta >= .001:
        raise ValueError(f"Export check failed: {delta}")
    evidence = dict(train=len(train), val=len(val), epochs=a.epochs, batch=a.batch,
                    learning_rate=a.lr, validation_loss=best, max_logit_difference=delta,
                    init_sha256=hashlib.sha256(a.init.read_bytes()).hexdigest() if a.init else None,
                    model_sha256=hashlib.sha256(candidate.read_bytes()).hexdigest())
    (a.output/"run.json").write_text(json.dumps(evidence, indent=2))


if __name__ == "__main__":
    main()
