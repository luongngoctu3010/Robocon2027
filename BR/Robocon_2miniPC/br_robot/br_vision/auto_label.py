"""Tu dong loc anh + danh khung (bounding box) theo MAU cho khoi do / xanh -> dataset YOLO.

Chay (doc thu muc anh vua chup, ke ca cac thu muc con):
  python auto_label.py --src dataset_raw

Ket qua trong thu muc dataset_yolo/:
  train/ valid/        anh + nhan dang YOLO (images/ labels/)
  data.yaml            file cau hinh de train
  preview/             anh da ve khung, de kiem tra bang mat
  preview_sheets/      bang tong hop nhieu anh/tam (xem nhanh nhat)
  review_no_box/       anh khong tim thay khoi (da loai khoi dataset)
  dataset_yolo.zip     nen san de upload len Kaggle hoac Roboflow

Mac dinh CHI nhan KHOI DO (1 class: earth_red). Muon them khoi xanh sau nay:  --colors red,blue
Luu y: 2 khoi cung mau dinh nhau/xep chong se thanh 1 khung -> can kiem tra va sua.
Nguong mau mac dinh (--sat 170) da chinh theo anh that: khoi do co do bao hoa ~210, canh cua/tuong nau do chi ~120.
"""
import argparse
import glob
import os
import shutil

import cv2
import numpy as np

IMG_EXT = (".jpg", ".jpeg", ".png", ".bmp")
DRAW = {"red": (0, 255, 0), "blue": (255, 120, 0)}                 # mau ve khung (BGR)
CLASS_NAME = {"red": "earth_red", "blue": "earth_blue"}


def sharpness(img):
    return float(cv2.Laplacian(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())


def signature(img):
    return cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (32, 18)).astype(np.float32)


def find_boxes(img, a):
    h, w = img.shape[:2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2HSV)
    H, S, V = cv2.split(hsv)
    all_masks = {
        "red": ((H <= 10) | (H >= 170)) & (S >= a.sat) & (V >= a.val),
        "blue": (H >= 100) & (H <= 135) & (S >= a.sat) & (V >= 40),
    }
    masks = {cid: all_masks[name] for cid, name in enumerate(a.colors)}
    k = max(5, int(w * 0.015)) | 1
    close_k = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
    open_k = np.ones((3, 3), np.uint8)
    found = []
    for cid, m in masks.items():
        m = m.astype(np.uint8) * 255
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, open_k)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, close_k)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < a.min_area * w * h:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if area / float(bw * bh) < 0.35:          # qua thua/manh -> khong phai khoi
                continue
            if not (0.25 <= bw / float(bh) <= 4.0):
                continue
            found.append((area, cid, x, y, x + bw, y + bh))
    found.sort(reverse=True)
    return [(cid, x1, y1, x2, y2) for _, cid, x1, y1, x2, y2 in found[: a.max_boxes]]


def yolo_line(cid, x1, y1, x2, y2, w, h):
    return f"{cid} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}"


def make_sheets(preview_dir, sheet_dir, per_sheet=12, cols=4, tile=(400, 225), max_sheets=30):
    files = sorted(glob.glob(os.path.join(preview_dir, "*.jpg")))
    os.makedirs(sheet_dir, exist_ok=True)
    n = 0
    for s in range(0, len(files), per_sheet):
        if n >= max_sheets:
            break
        chunk = files[s:s + per_sheet]
        rows = (len(chunk) + cols - 1) // cols
        sheet = np.full((rows * tile[1], cols * tile[0], 3), 30, np.uint8)
        for i, f in enumerate(chunk):
            im = cv2.resize(cv2.imread(f), tile)
            cv2.putText(im, os.path.basename(f)[:34], (4, tile[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
            r, c = divmod(i, cols)
            sheet[r * tile[1]:(r + 1) * tile[1], c * tile[0]:(c + 1) * tile[0]] = im
        n += 1
        cv2.imwrite(os.path.join(sheet_dir, f"sheet_{n:02d}.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default="dataset_raw", help="thu muc anh goc (quet ca thu muc con)")
    ap.add_argument("--out", default="dataset_yolo")
    ap.add_argument("--min-sharp", type=float, default=40.0, help="bo anh mo (thap hon nguong)")
    ap.add_argument("--min-diff", type=float, default=6.0, help="bo anh qua giong anh truoc (cang cao cang bo nhieu). 0 = giu het")
    ap.add_argument("--max-images", type=int, default=0, help="gioi han so anh giu lai (0 = khong gioi han)")
    ap.add_argument("--colors", default="red", help="mau can nhan, cach nhau dau phay: red | red,blue")
    ap.add_argument("--sat", type=int, default=170, help="nguong do bao hoa mau (thap hon = nhan nhieu mau hon, nhung de dinh tuong/cua nau do)")
    ap.add_argument("--val", type=int, default=60, help="nguong do sang toi thieu cua mau do")
    ap.add_argument("--min-area", type=float, default=0.004, help="dien tich khung toi thieu so voi anh (0.004 = 0.4%%)")
    ap.add_argument("--max-boxes", type=int, default=3, help="so khung toi da moi anh")
    ap.add_argument("--keep-empty", action="store_true", help="giu ca anh khong co khoi (nhan rong) lam anh nen")
    ap.add_argument("--no-zip", action="store_true")
    a = ap.parse_args()
    a.colors = [c.strip().lower() for c in a.colors.split(",") if c.strip()]
    bad = [c for c in a.colors if c not in CLASS_NAME]
    if bad or not a.colors:
        raise SystemExit(f"--colors chi nhan: {', '.join(CLASS_NAME)} (nhap sai: {bad})")
    names = [CLASS_NAME[c] for c in a.colors]

    paths = sorted(p for p in glob.glob(os.path.join(a.src, "**", "*"), recursive=True) if p.lower().endswith(IMG_EXT))
    if not paths:
        raise SystemExit(f"Khong thay anh nao trong '{a.src}'.")
    if os.path.exists(a.out):
        shutil.rmtree(a.out)
    for d in ("preview", "review_no_box"):
        os.makedirs(os.path.join(a.out, d))

    stats = dict(total=len(paths), blurry=0, dup=0, no_box=0, kept=0)
    kept = []  # (name, img, boxes)
    last_sig = None
    for p in paths:
        img = cv2.imread(p)
        if img is None:
            continue
        if a.min_sharp > 0 and sharpness(img) < a.min_sharp:
            stats["blurry"] += 1
            continue
        sig = signature(img)
        if a.min_diff > 0 and last_sig is not None and float(np.mean(np.abs(sig - last_sig))) < a.min_diff:
            stats["dup"] += 1
            continue
        last_sig = sig
        session = os.path.basename(os.path.dirname(os.path.abspath(p)))
        name = f"{session}_{os.path.splitext(os.path.basename(p))[0]}"
        boxes = find_boxes(img, a)
        if not boxes and not a.keep_empty:
            stats["no_box"] += 1
            cv2.imwrite(os.path.join(a.out, "review_no_box", name + ".jpg"), img)
            continue
        kept.append((name, img, boxes))
        if a.max_images and len(kept) >= a.max_images:
            break

    n = len(kept)
    if n == 0:
        raise SystemExit("Khong co anh nao co khoi. Thu giam --sat / --min-area, hoac kiem tra mau khoi.")
    chunk = max(5, min(25, n // 6))
    split = ["valid" if (i // chunk) % 6 == 5 else "train" for i in range(n)]  # chia theo doan lien tiep, khong ngau nhien
    if "valid" not in split:
        cut = max(1, int(n * 0.85))
        split = ["train"] * cut + ["valid"] * (n - cut)

    counts = {i: 0 for i in range(len(names))}
    for (name, img, boxes), sp in zip(kept, split):
        h, w = img.shape[:2]
        for sub in ("images", "labels"):
            os.makedirs(os.path.join(a.out, sp, sub), exist_ok=True)
        cv2.imwrite(os.path.join(a.out, sp, "images", name + ".jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(a.out, sp, "labels", name + ".txt"), "w") as f:
            f.write("\n".join(yolo_line(c, x1, y1, x2, y2, w, h) for c, x1, y1, x2, y2 in boxes))
        vis = img.copy()
        for c, x1, y1, x2, y2 in boxes:
            counts[c] += 1
            cv2.rectangle(vis, (x1, y1), (x2, y2), DRAW[a.colors[c]], 3)
            cv2.putText(vis, names[c], (x1, max(y1 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, DRAW[a.colors[c]], 2, cv2.LINE_AA)
        cv2.imwrite(os.path.join(a.out, "preview", f"{sp}_{name}.jpg"), vis, [cv2.IMWRITE_JPEG_QUALITY, 90])
    stats["kept"] = n

    with open(os.path.join(a.out, "data.yaml"), "w", encoding="utf-8") as f:
        f.write("path: .\ntrain: train/images\nval: valid/images\nnames:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(names)))

    sheets = make_sheets(os.path.join(a.out, "preview"), os.path.join(a.out, "preview_sheets"))
    if not a.no_zip:
        keep_dirs = {"train", "valid"}
        tmp = a.out + "_zipsrc"
        if os.path.exists(tmp):
            shutil.rmtree(tmp)
        os.makedirs(tmp)
        for d in keep_dirs:
            if os.path.isdir(os.path.join(a.out, d)):
                shutil.copytree(os.path.join(a.out, d), os.path.join(tmp, d))
        shutil.copy(os.path.join(a.out, "data.yaml"), tmp)
        shutil.make_archive(os.path.join(a.out, "dataset_yolo"), "zip", tmp)
        shutil.rmtree(tmp)

    print("=== KET QUA ===")
    print(f"Tong anh quet     : {stats['total']}")
    print(f"Bo vi mo          : {stats['blurry']}")
    print(f"Bo vi qua giong   : {stats['dup']}")
    print(f"Bo vi khong co khoi: {stats['no_box']}  (xem thu muc review_no_box)")
    print(f"Giu lai           : {n}  (train {split.count('train')}, valid {split.count('valid')})")
    print("So khung          : " + ", ".join(f"{names[i]}={counts[i]}" for i in range(len(names))))
    print(f"\nXEM NHANH: mo thu muc  {os.path.abspath(os.path.join(a.out, 'preview_sheets'))}  ({sheets} bang, moi bang 12 anh)")
    if not a.no_zip:
        print(f"File nen de upload : {os.path.abspath(os.path.join(a.out, 'dataset_yolo.zip'))}")


if __name__ == "__main__":
    main()
