#!/usr/bin/env python3
"""Giu cac ban va A2DP source cua IDF sau moi lan nang cap framework.

File bi sua (trong framework ESP-IDF, KHONG nam trong repo nay):
    components/bt/host/bluedroid/btc/profile/std/a2dp/btc_a2dp_source.c

Van de: ESP32 khong PSRAM, heap 8-bit luc stream Opus chi con ~20 KB.
A2DP source cap 1 buffer cho MOI goi SBC va giu toi 12 buffer trong TxAaQ.
Khi WiFi/BT coex lam ACL nghen, queue phinh ra -> heap can kiet / phan manh
-> `osi_malloc(BTC_MEDIA_AA_BUF_SIZE)` that bai lien tuc:
    E BT_OSI: malloc failed (caller=... size=1040)
    E BT_APPL: ERROR btc_media_aa_prep_sbc_2_send no buffer TxCnt 10
    E BT_L2CAP: l2cab is_cong_cback_context   (ca loat)
A2DP chet han (state van STREAMING, khong con data callback).

Hai patch:

1) BTC_MEDIA_AA_BUF_SIZE  (4096+16) -> (752+16) = 768 B
   IDF cap 4112 B cho moi buffer SBC, trong khi buffer chi chua
   `TxAaMtuSize` (= MTU cua sink, thuong 666 B). Cong thuc thuc te can:
       sizeof(BT_HDR) + BTC_MEDIA_AA_SBC_OFFSET + MTU
       = 8 + 24 + 666 = 698 B
   (752+16) = 768 B du cho ca MTU 735 (sink lon nhat) va quan trong hon:
   768 B VAN LOT trong cac free block 1024 B con lai khi heap bi phan manh.
   Truoc day 1040 B > 1024 B -> malloc that bai du con nguyen mot block
   1024 B (xem log `heap: free 5520 B, block lon nhat 1024 B`).

2) MAX_OUTPUT_A2DP_SRC_FRAME_QUEUE_SZ  (27) -> (12)
   TxAaQ giu toi 27 buffer SBC ~ 27 x 768 B ~ 20 KB - nhieu hon toan bo
   heap con lai. Gioi han 12 = 9.2 KB: du cho mot tick 30 ms (~10 frame
   44.1 kHz) va van con margin, nhung khong the an het heap. Khi link
   nghen, source tu throttle theo toc do drain thay vi chet.
   (Macro nay cung duoc dung lam nguong so FRAME moi tick; 12 >= 10.34
   frame/tick nen KHONG duoc ha nho hon ~11, neu khong source san xuat
   cham hon thoi gian thuc.)

Chay lai script sau moi lan cai lai / nang cap ESP-IDF:
    python scripts/patch_idf_a2dp_buf.py            # ap dung (idempotent)
    python scripts/patch_idf_a2dp_buf.py --check    # chi kiem tra (exit 1 neu chua patch)
    python scripts/patch_idf_a2dp_buf.py --revert   # tra ve gia tri goc
"""
import argparse
import os
import re
import sys

REL = os.path.join(
    "components", "bt", "host", "bluedroid", "btc", "profile", "std", "a2dp",
    "btc_a2dp_source.c",
)

# (nhan, regex voi group 1 = phan truoc, group 2 = gia tri, gia tri goc,
#  gia tri patch).  Gia tri hien tai co the la bat ky (ke ca ban patch cu
#  (1024+16)) - script chi can dat dung `want`.
PATCHES = [
    (
        "BTC_MEDIA_AA_BUF_SIZE",
        re.compile(r"(#define\s+BTC_MEDIA_AA_BUF_SIZE\s+)(\([^)]*\))"),
        "(4096+16)",
        "(752+16)",
    ),
    (
        "MAX_OUTPUT_A2DP_SRC_FRAME_QUEUE_SZ",
        re.compile(
            r"(#define\s+MAX_OUTPUT_A2DP_SRC_FRAME_QUEUE_SZ\s+)(\(\d+\))"
        ),
        "(27)",
        "(12)",
    ),
]


def find_file():
    candidates = []
    idf = os.environ.get("IDF_PATH")
    if idf:
        candidates.append(os.path.join(idf, REL))
    home = os.path.expanduser("~")
    candidates.append(os.path.join(home, ".platformio", "packages",
                                   "framework-espidf", REL))
    candidates.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   "..", "framework-espidf", REL))
    for c in candidates:
        if os.path.isfile(c):
            return os.path.normpath(c)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true",
                    help="chi kiem tra, khong sua file")
    ap.add_argument("--revert", action="store_true",
                    help="tra cac macro ve gia tri goc cua IDF")
    args = ap.parse_args()

    path = find_file()
    if not path:
        print("Khong tim thay btc_a2dp_source.c (dat IDF_PATH?)",
              file=sys.stderr)
        return 2

    with open(path, "r", encoding="utf-8", errors="surrogateescape",
              newline="") as f:
        text = f.read()

    changed = False
    failed = False
    for label, rx, orig, patched in PATCHES:
        want = orig if args.revert else patched

        m = rx.search(text)
        if not m:
            print("Khong thay #define %s trong %s" % (label, path),
                  file=sys.stderr)
            failed = True
            continue

        cur = m.group(2)
        if cur == want:
            print("OK: %-34s -> %s" % (label, cur))
            continue
        if args.check:
            print("CHUA PATCH: %-27s dang la %s, can %s"
                  % (label, cur, want))
            failed = True
            continue

        text = text[:m.start(2)] + want + text[m.end(2):]
        changed = True
        print("Da doi %-29s %s -> %s" % (label, cur, want))

    if changed:
        with open(path, "w", encoding="utf-8", errors="surrogateescape",
                  newline="") as f:
            f.write(text)

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
