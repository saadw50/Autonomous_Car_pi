"""Rebuild hybrid decisions from the published predictions. Standard library only."""
import csv
from pathlib import Path
from collections import defaultdict
from statistics import mean

BASE = Path(__file__).resolve().parents[1]


def combine(unet, windows):
    labels = {unet, windows}
    if not labels <= {"LEFT", "RIGHT", "STRAIGHT", "UNCLEAR"}:
        raise ValueError(labels)
    turns = labels & {"LEFT", "RIGHT"}
    if len(turns) == 2:
        return "UNCLEAR"
    if turns:
        return turns.pop()
    return "STRAIGHT" if "STRAIGHT" in labels else "UNCLEAR"


def read(name):
    with (BASE / name).open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def identity(row):
    return row["sample"], row["source"], int(row["frame"])


def check():
    gallery = {}
    for r in read("labeled/index.csv"):
        key = {"reviewed": "reviewed199", "guided": "guided67"}[r["panel"]], r["recording"], int(r["frame"])
        assert key not in gallery and (BASE / "labeled" / r["overlay"]).is_file()
        gallery[key] = r
    records = defaultdict(dict)
    for r in read("results/predictions.csv"):
        batch = records[identity(r)]
        assert r["method"] not in batch
        batch[r["method"]] = r
    assert len(records) == len(gallery) == 266
    for vote in read("results/fusion.csv"):
        key = identity(vote)
        batch = records[key]
        assert len(batch) == 6
        u, w = (batch[name]["prediction"] for name in ("UNet-ahead", "Windows-ahead"))
        pic = gallery[key]
        assert (u, w) == (pic["unet"], pic["windows"])
        assert vote["prediction"] == combine(u, w) == pic["hybrid"]
        assert all(v["truth"] == vote["truth"] == pic["reference"] for v in batch.values())
        batch["Vote-fusion"] = vote
    table = read("results/summary.csv")
    assert len(table) == 21
    for row in table:
        group = row["dataset"]
        data = [b[row["method"]] for (s, _, _), b in records.items()
                if s == group or (s == "reviewed199" and group == "nonoverlap133"
                                  and b["Vote-fusion"]["recording_segmentation_split"] == "no")]
        assert len(data) == int(row["frames"])
        f1 = []
        for name in ("RIGHT", "STRAIGHT"):
            tp = sum(r["truth"] == r["prediction"] == name for r in data)
            positives = sum(r["truth"] == name for r in data)
            predicted = sum(r["prediction"] == name for r in data)
            assert (tp, positives) == (int(row[name.lower() + "_correct"]), int(row[name.lower() + "_total"]))
            if positives:
                f1.append(2 * tp / (positives + predicted))
        if len(f1) == 2:
            assert round(100 * mean(f1), 2) == float(row["macro_f1_pct"])
        hits = sum(r["truth"] == r["prediction"] for r in data)
        assert hits == int(row["correct"])
        assert sum(r["prediction"] == "UNCLEAR" for r in data) == int(row["unclear"])
        if row["method"] == "Vote-fusion":
            print(f"{group}: {hits}/{len(data)} correct")
    print("Verified both branches, hybrid votes, gallery references and 21 comparison rows.")


if __name__ == "__main__":
    check()
