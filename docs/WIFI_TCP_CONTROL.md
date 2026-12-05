# Điều khiển WROOM qua Wi-Fi/TCP

ESP32-WROOM là Bluetooth A2DP Source và nhận lệnh từ ESP32-S3 (AI_BOT) qua
mạng Wi-Fi nội bộ của S3. Giao tiếp điều khiển không sử dụng ESP-NOW.

## Kết nối Wi-Fi

WROOM hoạt động ở chế độ Wi-Fi STA, tự kết nối SoftAP do S3 phát:

| Thiết lập | Giá trị |
|---|---|
| SSID | `AI_BOT` |
| Mật khẩu | `123456789` |
| Địa chỉ TCP server S3 | `192.168.4.1:3333` |
| Cấp phát địa chỉ WROOM | DHCP |

Thông tin này **không còn khai báo riêng** ở hai project: mọi hằng số nằm trong
`D:\git\AI_BOT\shared\bt_link_protocol.h`, và `scripts/sync_protocol.py` sinh ra
`src/bt/bt_link_protocol.h` ở project này (bản sao y hệt của
`src/link/bt_link_protocol.h` bên S3). Sửa file trong `shared/` rồi chạy lại
script — **không sửa tay** file sinh ra:

```powershell
Set-Location D:\git\AI_BOT
python scripts/sync_protocol.py          # sinh lai ca hai ban
python scripts/sync_protocol.py --check  # chi kiem tra
```

S3 vẫn kết nối router ở chế độ STA để liên lạc AI server; đồng thời chạy AP cho
WROOM. AP dùng cùng kênh radio với router nên không cần dò/chọn kênh thủ công.
WROOM sẽ tự nối lại Wi-Fi và TCP khi AP/router bị gián đoạn.

## Lệnh

Có thể gõ lệnh trên UART WROOM (COM3) hoặc gửi từ web S3 qua TCP. Bộ lệnh
production hiện tại chỉ có `cm00`..`cm04`:

| Lệnh | Tác dụng |
|---|---|
| `cm00` | In menu + danh sách lệnh |
| `cm01` | Quét Bluetooth tạm thời trong RAM; chỉ thiết bị kết nối A2DP thành công mới lưu NVS |
| `cm02 1\|2` | `1` = dừng Opus stream (giữ kết nối A2DP), `2` = dừng stream + ngắt A2DP |
| `cm03` | In trạng thái (A2DP, Opus stream, Wi-Fi/TCP, heap) |
| `cm04 [0-100]` | Xem/đặt âm lượng (software gain, lưu NVS) |
| `test-mp3` | Phát `data/sample.mp3` một lần qua loa A2DP đang kết nối |
| `help`, `status`, `devices`, `scan`, `connect <n\|ten>`, `stop`, `disconnect`, `pause`, `resume`, `volume`, `ping` | Lệnh chữ tương ứng |

Số menu `0..4` chỉ là nhãn hiển thị UART, không phải lệnh. Phải gửi mã `cmNN`
hoặc lệnh chữ. `cm05` trở lên không còn hợp lệ. Lệnh `channel` không còn dùng.

Khi A2DP đã kết nối, `scan` giữ nguyên kết nối nhưng tạm suspend media trong
khoảng 13 giây để tránh xung đột với Bluetooth A2DP. Nếu đang phát audio, hãy
đợi phát xong rồi quét; `test-mp3` không chạy đồng thời với scan. Sau scan, A2DP
vẫn kết nối và media sẽ chạy lại khi có lệnh phát tiếp theo. Chờ thao tác kết
nối A2DP đang bắt tay hoàn tất rồi mới quét. Kết quả scan không ghi flash;
WROOM chỉ lưu vào NVS các thiết bị đã kết nối A2DP thành công. Nguồn audio thông thường là stream
Opus từ S3 (voice AI, mic test, nhạc/radio). Lệnh `test-mp3` tạm dừng Opus, phát một lần
file `/spiffs/sample.mp3`, sau đó khôi phục đường Opus. File nằm trong
`data/sample.mp3`; nạp filesystem một lần bằng PowerShell từ thư mục project:
Lệnh dừng luồng PCM của S3 trước khi bắt đầu bài test.

```powershell
powershell -ExecutionPolicy Bypass -File tools\upload_fs.ps1 -Port COM3
```

Thay `COM3` bằng cổng WROOM đang dùng. Nút **Test device** trên web S3 gửi
cùng lệnh này và chỉ bật khi A2DP đã kết nối.

## Giao thức TCP/UDP

- S3 là server TCP tại `192.168.4.1:3333`; WROOM là client. WROOM bind UDP
  `:3334` để nhận audio.
- Lệnh, trạng thái, heartbeat, `OPUS_START`/`OPUS_END`/`PCM_STOP` đi TCP có
  khung `bt_link_packet_t` (magic `0xB7`, **version 3**, header 6 byte + payload
  tối đa `BT_LINK_PCM_CHUNK_LEN` = 512 byte). TCP xử lý partial send/receive
  và tự resync theo magic/version nếu lệch khung.
- **Payload STATUS = `[code u8][text NUL]`**: WROOM gửi `bt_link_status_code_t`
  (0..12 — `LINK_CONNECTED`, `LINK_BUSY`, `LINK_IDLE`, `OPUS_STARTED`,
  `OPUS_STOPPED`, `A2DP_CONNECTED`, `A2DP_DISCONNECTED`, `STREAM_PAUSED`,
  `STREAM_RESUMED`, `STATS`, `ERROR`), S3 quyết định theo `code`; phần text
  tiếng Việt chỉ để hiện trên web console. Nhờ vậy đổi câu chữ không làm hỏng
  logic bên S3.
- `OPUS_DATA` đi UDP dạng `[seq u16 LE][frame Opus]` (≤ 512 byte) ngay khi S3
  biết IP WROOM từ TCP peer; mất datagram chỉ gây glitch ngắn. Nếu chưa có UDP,
  S3 fallback gửi `OPUS_DATA` trong khung TCP (đường TCP reset baseline `seq`).
  WROOM bỏ qua datagram không phải từ IP S3 (`192.168.4.1`).
- **`seq` UDP + PLC**: `seq` tăng mỗi frame và reset khi `OPUS_START`/đổi peer.
  WROOM so với frame trước; thiếu N frame → `mat` += N, chèn tối đa
  `BT_LINK_UDP_MAX_PLC` (5) frame PLC (`opus_decode(NULL, 0)`) để lấp khoảng
  trống; đến trễ/trùng → `reorder` += 1 và bỏ qua. Dòng `stats` in
  `%lu mat/%lu plc` cạnh `ringday`.
- `OPUS_START` payload: `[0]=channels`, `[1..2]=sample_rate` (LE). S3 dùng
  24 kHz mono cho cả voice forward, mic và nhạc/radio. `OPUS_END` báo hết
  stream: WROOM phát nốt ring/hàng đợi; A2DP **vẫn giữ STREAMING** và data
  callback đọc toàn số 0 (im lặng) — **không** tự suspend nữa.
  `PCM_STOP` dừng decoder ngay nhưng cũng không đụng tới A2DP.
- Vì sao giữ stream: EW90 (và nhiều loa) tự ngắt A2DP nếu kết nối xong vài
  giây mà **không có stream** → `a2dp: disconnected reason=1` rồi page timeout
  `0x104`; đó đúng là hiện tượng "bấm Connect xong tắt/bật mic thì loa mất kết
  nối". Ngoài ra cờ `ESP_COEX_BT_ST_A2DP_STREAMING` chỉ được bật khi stream,
  nên suspend làm coex về "balance" và burst Wi-Fi (SSE/poll của web UI) có
  thể cắt ACL. `bt_a2dp_connect()` vì vậy để `s_suspended = false` → START
  ngay sau khi CONNECTED, và `bt_a2dp_resume()` không gửi thêm
  `CHECK_SRC_RDY` khi đã STREAMING (sink coi đó là "bad state" → ABORT).
  Heap vẫn được bảo vệ bởi guard 1536 B và `check_a2dp_stall()`.
- WROOM gửi `link:connected` khi kết nối và heartbeat mỗi 5 giây; báo
  `opus:a2dp-ready` khi A2DP thực sự stream, `a2dp: da ket noi` /
  `a2dp: da ngat ket noi` khi trạng thái A2DP đổi.
- Quy ước `seq` trong status: **0 = broadcast nền** (heartbeat, `opus:`,
  `a2dp:`, `link:connected`); **khác 0 = phản hồi cho đúng lệnh đó**. S3 chỉ
  coi một status là "đã trả lời" khi `seq` trùng lệnh đang chờ — nhờ vậy
  status định kỳ (10 s/lần) không còn vô tình tắt retry và báo "đã có phản hồi".
- Các dòng trạng thái đi theo thứ tự trên TCP; lệnh được S3 retry với cùng
  sequence nếu chưa nhận phản hồi. Trong lúc scan/connect dài, WROOM gửi
  `link:busy` rồi `link:idle`; `da nhan lenh: ...` chỉ là ACK sớm (không phải
  phản hồi cuối).
- WROOM tự decode Opus (ring PCM 44.1 kHz stereo) và đẩy vào callback A2DP;
  ring/queue đầy thì bỏ frame mới nhất, không block luồng TCP. Dòng thống kê
  tách rõ lỗi bitstream (`loi`), frame bị bỏ vì ring PCM đầy (`ringday`) và mất
  gói UDP (`mat`/`plc`) — `ringday` tăng là A2DP chậm/không đọc kịp, `mat` tăng
  là Wi-Fi rớt gói, cả hai đều không phải stream hỏng.
- Datagram UDP dài hơn `BT_LINK_UDP_MAX_LEN` (`2 + 512`) bị bỏ và log — đó
  không thể là `[seq][1 frame Opus]` hợp lệ.

## Hết buffer SBC của A2DP (`no buffer TxCnt 0`)

Triệu chứng trên UART WROOM (lặp mỗi ~30 ms, audio chết hẳn):

```
E BT_APPL: ERROR btc_media_aa_prep_sbc_2_send no buffer TxCnt 0
E BT_OSI: malloc failed (caller=0x400f966b size=4112)
```

(Log trước khi patch buffer; với bản đã patch, `size=4112` thành `size=768` và
`TxCnt` có thể là `10..11`.)

Nguyên nhân có hai tầng, cùng gốc "A2DP source giữ quá nhiều RAM":

1. **Buffer quá khổ:** stack cấp **một buffer 4112 B cho mỗi frame SBC**
   (`BTC_MEDIA_AA_BUF_SIZE = 4096 + 16`, trong khi buffer chỉ dùng ~666 B = MTU
   SBC). Sau khi patch còn **768 B** — quan trọng là 768 vẫn lọt trong các
   free block **1024 B** còn lại khi heap bị phân mảnh, còn 1040 thì không
   (log: `heap: free 5520 B, block lon nhat 1024 B`).
2. **Hàng đợi quá sâu:** `MAX_OUTPUT_A2DP_SRC_FRAME_QUEUE_SZ = 27` buffer
   trong `TxAaQ` (~111 KB trước patch, ~20.7 KB sau patch). Khi ACL/L2CAP nghẽn
   (Wi-Fi dùng chung radio), source vẫn bơm thêm frame cho tới khi đầy queue;
   27 × 768 B vẫn lớn hơn toàn bộ heap còn lại → đến `malloc(768)` cũng thất
   bại. Sau patch trần là **12** (~9.2 KB), đủ cho một tick 30 ms (~10 frame).
   Đây là lý do log mới thấy `TxCnt 10..11` (trước patch là `TxCnt 0..1`):
   buffer nhỏ hơn nên queue mới kịp phình ra trước khi hết RAM — chính là triệu
   chứng thứ hai mà trần 12 chặn lại.

Con số thật trên board:

| Đại lượng | Giá trị | Nguồn |
|---|---|---|
| Tick media | 30 ms | `BTC_MEDIA_TIME_TICK_MS` |
| PCM mỗi tick | 44 100 × 2 ch × 2 B × 30 ms = 5 292 B | `btc_a2dp_source_feeding_state_reset()` |
| PCM mỗi frame SBC | 8 subband × 16 block × 2 ch × 2 B = 512 B | `btc_get_num_aa_frame()` |
| Frame SBC mỗi tick | ~10,3 | 5 292 / 512 |
| Buffer cấp mỗi tick | ~3 (mỗi buffer chứa ~4 frame SBC ở MTU 666) | `btc_media_aa_prep_sbc_2_send()` |
| Buffer thường trực | log board mới: `TxCnt 0..1` (TxAaQ gần như rỗng) — xấu nhất từng thấy `4..5` | log `TxCnt` |

Heap nội bộ **sau khi stream bắt đầu** chỉ còn **5–18 KB** (đo được
`heap 5588` → `18672` → `9872`), và bị phân mảnh: `block` dao động 2304–14848.
Nguyên nhân tụt ~20 KB ngay khi vào stream: task giải mã Opus (**10 KB stack**),
thread A2DP source và AVRCP. Lưu ý `stack HWM=1748 byte` là **số byte còn
trống**, tức opus_decode đã dùng ~8.5 KB — **không** cắt stack được (thử cắt
xuống 5 KB ra `stack HWM=0 byte` rồi `RTCWDT_RTC_RESET`). Mọi
lần `malloc(4112)` thất bại đều rơi đúng lúc `block` < 4112
(`heap 5588/block 2304`, `heap 9872/block 3456`) trong khi `TxCnt 0..1` — nên
đây là **thiếu block liên tục**, không phải TxAaQ sâu. `32bit` 30–43 KB chỉ là
IRAM, **không** cấp được buffer byte, đừng đọc nhầm là "còn nhiều RAM". Dòng
`feed:` cho thấy ~310 lần gọi/s (~160 KB/s) ≈ real-time, tức A2DP không bị
"đói" dữ liệu — đây là bài toán RAM, không phải tốc độ đọc.

`E BT_L2CAP: l2cab is_cong_cback_context` là guard chống đệ quy trong
`l2c_link_check_send_pkts()`: congestion callback của L2CAP gọi lại hàm gửi nên
lần gọi lồng bị bỏ. Spam nhiều nghĩa là ACL đang nghẽn/giành radio với Wi-Fi —
nó làm TxAaQ dài thêm, tức **nguyên nhân gián tiếp**, không phải lỗi riêng.

Firmware hiện tại xử lý theo 4 lớp:

| Lớp | Việc làm |
|---|---|
| Giảm trần cấp phát Wi-Fi | `CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM` 16 → 8 → **6**, `DYNAMIC_RX_BUFFER_NUM` 8 → **6** (IDF mặc định 32; ~1.6 KB/buffer). TX chỉ gửi status/heartbeat và TCP SND_BUF 4096 giới hạn ~3 segment chưa ACK; RX đủ cho TCP WND 5120 + UDP Opus. Tổng thêm ~6.4 KB cho A2DP. Static RX 2, `RX_BA_WIN` 4 |
| Ưu tiên radio cho BT | `coex_stream()` bật/tắt `ESP_COEX_BT_ST_A2DP_STREAMING` (`esp_coex_status_bit_set/clear`) lúc START / SUSPEND / DISCONNECT. IDF **không** set bit này ở đâu trong bluedroid, nên trước đây coex luôn ở "balance" và Wi-Fi (beacon 102 ms + ACK Opus) chen giữa các gói ACL → L2CAP nghẽn → TxAaQ dài |
| Giữ stack Opus đủ lớn | `OPUS_DECODE_TASK_STACK` = **10 KB** (giữ nguyên). `stack HWM=1748 byte` là *free* sau khi đã dùng ~8.5 KB; cắt xuống 5 KB gây `stack HWM=0` + `RTCWDT_RTC_RESET`. Heap được trả lại bằng patch buffer SBC bên dưới, không phải bằng cắt stack |
| Giảm buffer SBC (patch IDF) | `BTC_MEDIA_AA_BUF_SIZE` 4112 → **768** — 768 lọt trong free block 1024 B còn lại khi heap phân mảnh (1040 thì không). Xem mục dưới, cần chạy lại `scripts/patch_idf_a2dp_buf.py` sau khi nâng cấp IDF |
| Chặn TxAaQ phình (patch IDF) | `MAX_OUTPUT_A2DP_SRC_FRAME_QUEUE_SZ` 27 → **12** (~9.2 KB). `btc_get_num_aa_frame()` chỉ cấp thêm khi `nb_frame ≤ MAX − queue_len`, nên trần 12 tự throttle theo tốc độ drain của L2CAP thay vì ăn hết heap khi link nghẽn. 12 vẫn > ~10.3 frame/tick (44.1 kHz) nên không bóp real-time |
| Giảm hàng đợi TX link | `TX_QUEUE_LEN` 16 → **8** (mỗi phần tử ~200 B): bớt ~1.6 KB DRAM nội bộ thường trực, tăng cơ hội `malloc(768)` thành công |
| Chẩn đoán | Dòng `heap: free N B, block lon nhat N B, min N B` in mỗi 60 s, và **ngay lập tức** khi block lớn nhất < 2 KB (kèm `heap_caps_print_heap_info` tối đa 3 lần). Dòng `feed:` in thêm `heap/block/32bit`: `block < 768` đúng lúc stream là chắc chắn sắp có `no buffer` |
| Tự hồi phục | `check_a2dp_stall()` có **hai** đường:<br>• *Không đọc được PCM*: Opus + A2DP `STREAMING` + `bt_a2dp_feed_bytes()` **không tăng 4 s** + ring PCM ≥ 50 %.<br>• *Áp lực heap*: block lớn nhất < **1536 B** liên tục **500 ms** (frame SBC 768 B sắp/đã fail — `feed_bytes` vẫn tăng nên đường trên không bắt được).<br>Cả hai ⇒ `bt_a2dp_suspend()` (flush TxAaQ, trả lại tới ~9.2 KB) rồi `bt_a2dp_resume()` sau 1.5 s; nếu vẫn thiếu thì lặp lại. Log: `A2DP khong doc PCM 4 s (...)` hoặc `Heap thieu block 1536 B 500 ms (...)` |

Lưu ý: **không tắt được cover art/GOEPC** trên IDF 5.5.0 — đặt
`CONFIG_BT_AVRCP_CT_COVER_ART_ENABLED=n` làm build fail
(`btc_avrc.c: 'btc_rc_cb_t' has no member named 'rc_cover_art_connected'`),
nên `sdkconfig.defaults` giữ `y`. Muốn giảm thêm heap phải xử lý ở phía khác
(giảm ring/decoder reserve trong `audio_stream.c`, hoặc dùng board có PSRAM).

### Loa ngắt kết nối A2DP sau khi dừng stream / tắt-bật mic

Triệu chứng: bấm **Test mic** rồi dừng, hoặc vừa **Connect** xong rồi tắt/bật
mic → loa báo mất kết nối Bluetooth (`a2dp: disconnected reason=1`, sau đó
`ACL connect failed status=0x104` = page timeout).

Có hai nguyên nhân, đã sửa cả hai:

1. `bt_a2dp_suspend()` cũ gửi `ESP_A2D_MEDIA_CTRL_SUSPEND` cả khi A2DP mới ở
   trạng thái CONNECTED (stream chưa START). AVDTP SUSPEND trên stream chưa
   start là lỗi giao thức ("bad state") → ESP-IDF ABORT stream, một số loa
   (EW90) ngắt luôn A2DP.
2. `bt_a2dp_connect()` cũ để `s_suspended = true`: A2DP **kết nối nhưng không
   stream** cho tới khi có TTS/nhạc. EW90 tự ngắt một A2DP "câm" sau vài giây,
   và vì stream không chạy nên cờ `ESP_COEX_BT_ST_A2DP_STREAMING` không được
   bật → burst Wi-Fi (SSE/poll của web UI, đúng lúc đổi trạng thái mic) có thể
   cắt ACL.

Đã sửa:

- `bt_a2dp_connect()` đặt `s_suspended = false`: START ngay sau `CONNECTED`,
  data callback đọc toàn số 0 khi không có PCM → link luôn "có stream".
- Bỏ idle timer 10 s (không tự suspend sau `OPUS_END`/`PCM_STOP` nữa); A2DP
  giữ `STREAMING` + im lặng. Heap vẫn được bảo vệ bởi guard 1536 B và
  `check_a2dp_stall()`.
- `bt_a2dp_resume()` không gửi `CHECK_SRC_RDY` khi đã `STREAMING` (START/
  CHECK trùng cũng làm sink ABORT stream).
- `bt_a2dp_suspend()` chỉ gửi AVDTP SUSPEND khi đang `STREAMING` hoặc có
  START đang chờ; còn lại chỉ đặt cờ (log `Suspend co (state N, chua stream...)`).
- `bt_a2dp_force_stream()` không gửi `CHECK_SRC_RDY/START` trùng khi ACK còn
  đang chờ (< 2 s).

Log chẩn đoán: WROOM in đầy đủ
`Da ngat ket noi A2DP (...): reason=N, state truoc=N, manual=N, suspended=N, heap=..., block=...`
và **dòng broadcast gửi S3** cũng mang đủ trường:
`a2dp: disconnected reason=N st=N man=N susp=N rssi=N heap=... blk=...`
(`reason=1` = `ESP_A2D_DISC_RSN_ABNORMAL`, mất tín hiệu; `susp=1` nghĩa là
lúc rớt stream đang bị suspend — nếu thấy `susp=1` thì còn chỗ nào đó gọi
suspend sai; `blk` < 1536 là nghen heap).

### Patch framework: buffer + hàng đợi A2DP (đã áp dụng)

Hai macro trong cùng file `components/bt/host/bluedroid/btc/profile/std/a2dp/btc_a2dp_source.c`:

- `BTC_MEDIA_AA_BUF_SIZE` 4112 → **768** (`752+16`). Buffer chỉ chứa
  `TxAaMtuSize` (= MTU của sink, 666 B), nên 768 vẫn dư chỗ cho
  `sizeof(BT_HDR)` (8) + `BTC_MEDIA_AA_SBC_OFFSET` (24) + MTU (666) = 698 B;
  `TxAaMtuSize` **không đổi** ⇒ âm thanh giống hệt, chỉ giảm 5× RAM
  (25–35 KB → 6–9 KB). Điểm mấu chốt: **768 lọt trong free block 1024 B** còn
  lại khi heap bị phân mảnh, còn bản 1040 thì không (`malloc(1040)` fail với
  `heap: free 5520 B, block lon nhat 1024 B`).
- `MAX_OUTPUT_A2DP_SRC_FRAME_QUEUE_SZ` 27 → **12**. Giới hạn số buffer SBC
  trong `TxAaQ`; khi link nghẽn, source tự throttle thay vì phình tới 20 KB.
  12 buffer ≈ 9.2 KB, vẫn trên mức ~10.3 frame một tick 30 ms nên không gây
  "đói" dữ liệu.

Không override được bằng `-D` vì macro không có `#ifndef`.

Đây là file **ngoài repo** (framework ESP-IDF), nên sau mỗi lần cài lại/nâng cấp
IDF phải chạy lại:

```bash
python scripts/patch_idf_a2dp_buf.py          # áp dụng (idempotent)
python scripts/patch_idf_a2dp_buf.py --check  # exit 1 nếu chưa patch
python scripts/patch_idf_a2dp_buf.py --revert # trả về giá trị gốc của IDF
```

Bằng chứng cần patch (log board, `TxCnt 0..1` = TxAaQ rỗng): malloc 4112 chỉ
thất bại khi `block` < 4112 — `heap 5588/block 2304`, `heap 9872/block 3456` —
nên đây là **thiếu block liên tục**, không phải queue sâu. Sau khi hạ xuống
1040 vẫn còn lỗi vì heap phân mảnh chỉ còn block **1024 B**:
`heap: free 5520 B, block lon nhat 1024 B` + `malloc failed size=1040` liên
tục, nên phải hạ tiếp xuống **768 B** (lọt block 1024). `32bit` 30–43 KB chỉ
là IRAM (không cấp được buffer byte), không phải RAM dùng được.

## Kiểm tra và xử lý sự cố

1. Nạp firmware mới cho cả hai board.
2. S3 cần báo `SoftAP AI_BOT san sang` và `TCP server san sang`.
3. WROOM cần báo đã nhận IP, sau đó `TCP link toi S3 da ket noi`.
4. UART S3 cần hiện `[WROOM] ket noi TCP qua Wi-Fi AP AI_BOT`; tiếp theo menu từ
   `cm00` sẽ được chuyển tới UART S3.
5. Nếu TCP mất, kiểm tra nguồn của cả hai board, log Wi-Fi reconnect và địa
   chỉ server `192.168.4.1:3333`; chạy `python scripts/sync_protocol.py --check`
   để chắc hai header còn đồng bộ (protocol v3 **không tương thích ngược**, phải
   nạp cả hai board cùng lúc).
6. Dòng `opus: ... ring N/M B` phải có `M = 8192` (hoặc 4096 nếu heap quá chật).
   Thấy `M = 12288/16384` nghĩa là board **đang chạy firmware cũ** — log đó
   không dùng để chẩn đoán bản hiện tại, nạp lại WROOM trước.
7. Khi nghi heap: đọc `heap: free ..., block lon nhat ..., min ...` (mỗi 60 s,
   chỉ khi Opus chạy) và dòng `feed: ... (heap N, block N, 32bit N, rssi N)`
   (mỗi 500 lần gọi data callback, ~1.6 s — chạy cả khi test MP3). Nếu
   `block` < 768 trong lúc đang stream thì A2DP sắp/đang lỗi buffer 768 B;
   `heap_caps_print_heap_info` (in ngay sau đó, tối đa 3 lần) cho biết block
   768 B còn lại bao nhiêu và ai đang giữ RAM. `32bit` cao mà `block` thấp nghĩa
   là RAM chỉ còn ở dạng IRAM (không cấp được buffer byte), không phải "còn
   nhiều RAM".

Wi-Fi và Bluetooth Classic cùng chạy trên WROOM; thay đổi Wi-Fi/AP hoặc reconnect
có thể làm A2DP bị ảnh hưởng ngắn. Nếu Bluetooth không hoạt động, dùng UART
WROOM kiểm tra riêng A2DP trước, rồi mới kiểm tra log TCP.
