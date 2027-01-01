"""Hieu chuan 1 lan de uoc luong KHOANG CACH tu kich thuoc khung (khong can camera depth).

Cong thuc:  Z = f * H_that / h_pixel      (h_pixel = chieu cao khung khoi trong anh)
Can tim f (tieu cu tinh bang pixel) cua camera cua ban.

CACH LAM
1) Dat khoi do cach camera DUNG D met (do bang thuoc, tu mat kinh camera den mat truoc khoi).
   Khoi nam tron trong khung hinh (khong bi cat o mep). Nhin ngang, camera gan nhu thang.
2) Hoac chup 1 anh bang dung camera + dung do phan giai roi chay:
     python calibrate_distance.py --image anh.jpg --distance 1.0 --real-height 0.35
   Hoac xem truc tiep tu camera (bam SPACE de lay mau, Q de tinh ket qua):
     python calibrate_distance.py --camera 1 --distance 1.0 --real-height 0.35 --width 640 --height 480
3) Chep 3 dong in ra vao config.yaml (muc size_distance). Nen lam o 2-3 khoang cach (0.6 m, 1 m, 1.5 m)
   va chay lai de kiem tra con so co on dinh khong.

LUU Y: focal phu thuoc do phan giai. Do o do phan giai nao thi chay thuc te o do phan giai do
(chuong trinh se tu doi focal theo chieu rong anh neu ban chay o do phan giai khac).
Ket qua tot nhat khi nhin ngang; camera nhin cheo xuong thi chieu cao khung bi tang (mat tren cua khoi) va uoc luong bi lech.
"""
import argparse
import statistics
import sys

import cv2

from auto_label import find_boxes


def red_box(img, a):
    boxes = find_boxes(img, a)
    return boxes[0][1:] if boxes else None      # (x1, y1, x2, y2) cua khung lon nhat


def focal_from_heights(heights_px, distance_m, real_height_m):
    h = statistics.median(heights_px)
    return h * distance_m / real_height_m


def report(heights, widths, args, frame_w):
    f = focal_from_heights(heights, args.distance, args.real_height)
    spread = (max(heights) - min(heights)) / statistics.median(heights) * 100 if len(heights) > 1 else 0.0
    print(f"\nSo mau: {len(heights)} | chieu cao khung trung vi: {statistics.median(heights):.1f} px (dao dong {spread:.1f}%)")
    print("\nCHEP VAO config.yaml:\n")
    print("size_distance:")
    print(f"  real_height_m: {args.real_height}")
    print(f"  focal_px: {f:.1f}")
    print(f"  calib_width: {frame_w}")
    if spread > 8:
        print("\nCANH BAO: chieu cao khung dao dong nhieu giua cac mau -> khung chua on dinh, thu lai o anh sang tot hon / khoi nam tron trong hinh.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--distance", type=float, required=True, help="khoang cach that tu camera den khoi (met)")
    ap.add_argument("--real-height", type=float, default=0.35, help="chieu cao that cua khoi (met). Do bang thuoc!")
    ap.add_argument("--image", nargs="*", help="anh chup san o khoang cach do (1 hoac nhieu anh)")
    ap.add_argument("--camera", default="0")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--sat", type=int, default=170)
    ap.add_argument("--val", type=int, default=60)
    ap.add_argument("--min-area", type=float, default=0.004)
    args = ap.parse_args()
    a = argparse.Namespace(sat=args.sat, val=args.val, min_area=args.min_area, max_boxes=1, colors=["red"])

    heights, widths, frame_w = [], [], None
    if args.image:
        for p in args.image:
            img = cv2.imread(p)
            if img is None:
                print(f"Khong doc duoc anh: {p}")
                continue
            frame_w = img.shape[1]
            b = red_box(img, a)
            if b is None:
                print(f"{p}: khong thay khoi do")
                continue
            x1, y1, x2, y2 = b
            if y1 <= 2 or y2 >= img.shape[0] - 3:
                print(f"{p}: khoi bi cat o mep tren/duoi -> bo qua")
                continue
            heights.append(y2 - y1)
            widths.append(x2 - x1)
            print(f"{p}: khung {x2 - x1}x{y2 - y1} px")
        if not heights:
            sys.exit("Khong co anh hop le.")
        report(heights, widths, args, frame_w)
        return

    cap = cv2.VideoCapture(int(args.camera) if str(args.camera).isdigit() else args.camera,
                           cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY)
    if not cap.isOpened():
        sys.exit("Khong mo duoc camera. Thu --camera 1 hoac 2.")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    collecting = False
    print("SPACE: bat/tat lay mau | Q: tinh ket qua")
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        frame_w = frame.shape[1]
        b = red_box(frame, a)
        vis = frame.copy()
        if b:
            x1, y1, x2, y2 = b
            valid = y1 > 2 and y2 < frame.shape[0] - 3
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0) if valid else (0, 165, 255), 2)
            if collecting and valid:
                heights.append(y2 - y1)
                widths.append(x2 - x1)
        cv2.putText(vis, f"{'DANG LAY MAU' if collecting else 'TAM DUNG'}  mau={len(heights)}  (SPACE/Q)", (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255) if collecting else (255, 255, 0), 2)
        cv2.imshow("Hieu chuan khoang cach", vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord(" "):
            collecting = not collecting
        if k in (ord("q"), 27):
            break
    cap.release()
    cv2.destroyAllWindows()
    if not heights:
        sys.exit("Chua lay duoc mau nao.")
    report(heights, widths, args, frame_w)


if __name__ == "__main__":
    main()
