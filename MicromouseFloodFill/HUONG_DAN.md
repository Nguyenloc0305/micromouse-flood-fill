# Hướng dẫn chạy code Micromouse Flood Fill (Mysterious Maze 2026)

## Đặt xe
Đặt xe ở **tâm ô Start (0,0)**, góc dưới bên trái, mũi xe hướng lên (chạy dọc theo tường trái ngoài cùng).

## Chọn chế độ bằng DIP rồi bấm và nhả nút

**Cách gạt (theo nhãn ON in trên mạch):** chế độ = (CT1 ON → 1) + (CT2 ON → 2) + (CT3 ON → 4). Công tắc 4 không dùng. Ví dụ: chế độ 1 = chỉ CT1 ON; chế độ 2 = chỉ CT2 ON; chế độ 6 = CT2 + CT3 ON; tất cả OFF = chế độ 0. Lệnh `S` qua serial in `DIP=` để kiểm tra. (DIP trên xe này đi dây ngược và đảo thứ tự so với UKMARS gốc; code đã bù.)
⚠️ Không dùng DIP 7 để hiệu chuẩn: hãy dùng lệnh serial `C` (ô kín) rồi `K` (hành lang).
LED nháy (số chế độ + 1) lần để xác nhận. Sau đó xe chờ 0,7 giây rồi mới chạy.

| DIP | Chế độ |
|---|---|
| 0 | **THI**: nếu đã có bản đồ thì chạy SPEED RUN, chưa có thì SEARCH |
| 1 | Xóa bản đồ và SEARCH lại (lượt 1 trên mê cung mới) |
| 2 | SPEED RUN an toàn (chậm hơn) |
| 3 | Xem giá trị cảm biến và encoder trên Serial 115200 |
| 4 | Test đi thẳng 4 ô |
| 5 | Test quay 4 lần phải, rồi 4 lần trái |
| 6 | In bản đồ đã lưu |
| 7 | **Hiệu chuẩn cảm biến** |

Khi xe đang chạy, bấm nút để dừng khẩn cấp.

## Các bước bắt buộc trước khi thi
1. **DIP 3:** đẩy xe bằng tay, kiểm tra encoder trái và phải đều **tăng** khi xe tiến. Đưa tay lại gần từng cảm biến, giá trị của cảm biến đó phải tăng lên.
2. **DIP 7:** đặt xe ở giữa một ô có tường trái, phải và trước, rồi bấm nút. Giá trị được lưu vào EEPROM, không cần nạp lại code. Nên hiệu chuẩn lại tại sân thi vì ánh sáng ở đó khác.
3. **DIP 5:** nếu xe quay thiếu thì tăng `COUNTS_PER_DEG`, quay dư thì giảm.
4. **DIP 4:** đo quãng đường thực tế rồi chỉnh `COUNTS_PER_MM`.
5. `CELL_MM` = 180: tâm ô cách tâm ô kế bên 180 mm (đã xác nhận với mê cung thật).

## Chiến lược thi
- **Lượt 1:** dùng DIP 1. Xe dò tới đích, rồi tự quay về Start và dò thêm đường. Bản đồ được lưu EEPROM liên tục.
- **Lượt 2 và 3:** dùng DIP 0, xe chạy SPEED RUN. Nếu bị va tường thì giảm `RUN_PWM_FAST` hoặc chuyển sang DIP 2.
- LED nháy nhanh 6 lần khi xe về tới Start nghĩa là đường đã biết chắc chắn là đường ngắn nhất.

## Các tham số tốc độ (đầu file .ino)
`SEARCH_PWM` (mặc định 130), `RUN_PWM_FAST` (230), `ACCEL_STEP`, `DECEL_K`.
Tăng dần từng nấc. Nếu xe phanh không kịp, đâm vào tường thì giảm `DECEL_K`.

## Lệnh Serial để tinh chỉnh (115200 baud, mỗi lệnh 1 dòng, xe trả lời bằng `OK`)
| Lệnh | Tác dụng |
|---|---|
| `S` | Đọc giá trị cảm biến và encoder |
| `M pl pr ms` | Chạy 2 động cơ với PWM pl/pr trong ms mili giây (nhớ kê bánh lên) |
| `T deg` | Quay tại chỗ deg độ (dương là trái, âm là phải) |
| `D mm pwm` | Đi thẳng mm milimét rồi dừng |
| `W pwm deg` | Quay chậm và in log từng chu kỳ (dùng để tìm COUNTS_PER_DEG) |
| `C` | Hiệu chuẩn cảm biến (xe giữa ô kín, trục bánh ở tâm ô) |
| `K` | Hiệu chuẩn riêng 2 cảm biến cạnh (xe giữa ô trong hành lang, tường 2 bên). Chạy SAU `C` |
| `G mm pwm` | Chạy thẳng liên tục, chỉ giữ hướng bằng encoder (không bám tường), in cảm biến mỗi 10 ms. Dùng để chỉnh trim: hai cảm biến cạnh phải giữ đều |
| `Q lc rc fc` | Ghi thẳng mốc hiệu chuẩn (cạnh trái, cạnh phải, trước). Giá trị hiện dùng: `Q 22 16 136` |
| `P` / `P k v` | Xem / đặt tham số. k: m=COUNTS_PER_MM, d=COUNTS_PER_DEG, e=ngắt quay sớm, p=MIN_PWM, l/r=trim bánh trái/phải (%) |

Tham số đặt bằng lệnh `P` được lưu vào EEPROM, không cần nạp lại code.

## Kết quả tinh chỉnh khi kê bánh (18/12/2026)
- Encoder trái và phải đếm đúng bánh, không mất xung. Phanh dừng trong khoảng 8 mm.
- Hai bánh lệch dưới 1% nên giữ trim 100/100.
- Bánh bắt đầu quay ở PWM 15–20 khi kê bánh. Đã đặt MIN_PWM = 35.
- PWM 230: khoảng 4270 xung/s khi kê bánh, tức chỉ khoảng 0,2 m/s (con số 0,93 m/s trước đây tính theo hệ số sai). Động cơ hộp số lớn là giới hạn tốc độ chính.
- **Còn phải làm trên mê cung:** COUNTS_PER_DEG (tự đo bằng lệnh W), COUNTS_PER_MM (cần đo bằng thước) và kiểm tra cảm biến F2.

## Khôi phục firmware cũ
Firmware cũ đã được sao lưu ở `backup/firmware_cu_truoc_khi_nap.hex`.

## Kết quả tinh chỉnh trong mê cung (18/12/2026)

- Sửa lỗi gán chân cảm biến (có từ code cũ). Đúng theo UKMARS: A0 = trước-phải, A1 = cạnh phải, A2 = cạnh trái, A3 = trước-trái.
- COUNTS_PER_DEG = 13,68 (sau khi chỉnh lại); TURN_EARLY = 22; tốc độ quay 120/60.
- COUNTS_PER_MM = 21,66 (đi 1 ô = khoảng 3900 xung, đã kiểm tra bằng thước).
- CELL_MM = 180.
- Hiệu chuẩn: `C` trong ô kín (trước 158), sau đó `K` trong hành lang (cạnh trái 22, phải 16).
- Khi đặt xe ở ô xuất phát: TRỤC BÁNH phải ở tâm ô (không phải thân xe), vì xe quay quanh trục bánh.

## Kết quả chạy thử mê cung lần 1 (18/12/2026)

- Encoder không nhận ra khi 2 bánh lệch nhau vài % (số đếm bị "khóa" bằng nhau), nên xe đi lệch phải. Đã bù bằng trim trái 97% (`P l 97`).
- Cảm biến trước tầm rất ngắn: khoảng 0 khi tường xa hơn 145 mm, khoảng 10 ở 120 mm, khoảng 40 ở 100 mm. Đã đổi điểm đọc tường còn 30 mm trước tâm ô, ngưỡng tường trước khoảng 8.
- Đã tăng tốc độ: dò 220, chạy nhanh 255, an toàn 220, quay 200/80.
- Đã tắt bước căn mũi xe theo tường trước (USE_FRONT_ALIGN 0) vì mỗi bức tường cho giá trị khác nhau rất nhiều (41 tới 136 ở cùng vị trí), căn theo đó làm xe húc tường.
- Lệnh `V 1` (gửi cùng lúc với `D`) in vị trí, cảm biến cạnh, lệch encoder và lực lái mỗi 10 ms. Khi chạy mê cung, log in thêm dòng `DEC` (hướng xe chọn ở mỗi ô).

## Chạy nhanh bằng A* theo thời gian (cập nhật 2026-12-19)
- Lượt DÒ vẫn dùng **Flood Fill**. Lượt CHẠY NHANH (DIP tắt hết) dùng **A\*** để tìm đường **tốn ít thời gian nhất** trên các cạnh đã biết là mở (không phải đường ít ô nhất).
- Chi phí (đơn vị 0,2 s): mỗi ô thẳng `AS_CELL = 4` (≈0,8 s ở PWM 255), mỗi lần quay 90° `AS_TURN = 5` (≈1,0 s gồm phanh + quay + tăng tốc). Chỉnh 2 hằng số này trong code nếu đo lại thời gian quay.
- Trạng thái A\* = (ô, trục đang đi). Heuristic = chi phí khi không có tường, nên luôn cho đường tối ưu. f lưu modulo 256 nên dùng được cho đường dài hơn 51 s.
- Lệnh serial:
  - `R`: xem trước đường A\* sẽ chạy (số ô, số khúc cua, thời gian ước tính, các đoạn B/D/N/T + số ô). Xe không chạy.
  - `A`: in bản đồ + độ dài đường đã biết / tối ưu có thể.
  - `B 0|1`: ô xuất phát góc dưới-trái (luật thi) / góc dưới-phải.
  - `Z seed extra`: tự kiểm tra A\* trên mê cung giả lập (đã khớp Dijkstra 20/20).

## Dò từng ô, không bám tường (cập nhật 2026-12-19)
- `USE_WALL_STEER 0`: tắt lái bám tường, khi chạy thẳng chỉ giữ hướng bằng encoder. Đặt lại 1 nếu muốn bật.
- Lượt dò: chạy đúng 1 ô (180 mm) → dừng → chờ 80 ms (`STEP_PAUSE_MS`) → đọc trái/phải/trước khi đứng yên → Flood Fill quyết định đi thẳng / quay 90° / quay 180°.
- Tường trước khi đứng yên: `F > FRONT_STILL_TH` (18). Tường cạnh: ngưỡng hiệu chuẩn (L>10, R>7).
- Lượt chạy nhanh (A\*) vẫn chạy liền mạch theo đoạn thẳng.

## Tự chỉnh vuông góc với tường trước (cập nhật 2026-12-19)
- Mỗi lần dừng ở ô có tường trước (và sau khi quay mà thấy tường), xe xoay nhẹ cho tỉ số F1/F2 về `FRONT_RATIO0 = 1.98` (đo khi xe vuông góc).
- Kiểm tra: lệch -10,5° … +9,7° đều về trong ±0,4°. Lệnh `J` để thử (log `SQ góc_trước -> góc_sau`).
- Nếu đổi mê cung/tường khác màu: đặt xe vuông góc tường trước, đọc `S`, đặt lại `FRONT_RATIO0 = F1/F2`.
