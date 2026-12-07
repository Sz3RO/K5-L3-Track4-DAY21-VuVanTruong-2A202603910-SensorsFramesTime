# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

MSHV: 2A202603910. Mọi số liệu bên dưới lấy từ `results/` do `python run.py all` sinh ra trên log `data/my_log/` của MSHV này.

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai extrinsics (ᴮT_L): LiDAR được lắp lệch so với giá trị trong `calib.json`, gồm một góc xoay nhỏ quanh trục đứng và/hoặc một độ dịch ngang. Khi đứng yên thì thời gian không gây lệch, nên chỉ còn hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Lệch thời gian τ: timestamp LiDAR trễ hơn thời điểm đo thật, nên ta dùng pose ở thời điểm sai (robot đã đi thêm v·τ) để đưa điểm về mốc ảnh. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ f·d/Z, giảm theo 1/Z (cọc gần lệch nhiều, cọc xa gần như không lệch). Lệch xoay θ cho Δu ≈ f·tanθ, gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian: độ dời ≈ v·τ, tỉ lệ thuận với vận tốc (1,5 m/s lệch gấp đôi 0,75 m/s). Khi quay thì lệch góc ≈ ω·τ. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ): xoay 90°/s làm mọi cọc dịch ngang rất nhanh trong ảnh (cọc xa dịch càng nhiều), nên một sai số τ nhỏ cũng gây lệch pixel lớn. S0 không đo được τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe): sai số tăng tuyến tính và nhỏ. IMU có bias, tích phân hai lần nên sai số tăng theo t². Giữ mẫu GNSS cuối thì sai bằng cả quãng đường đã đi (≈ 45 m). |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 | 2 khoảng: t = 3,140 s dài 66,9 ms và t = 17,707 s dài 66,8 ms (mỗi khoảng mất 1 khung) | — |
| LiDAR | 10,00 | không có | 81,7 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | t = 11,95 s, dài 3,10 s (đi dưới mái che) | 2052,2 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 28,76, encoder 0,26, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc đo được có bias b không đổi. Tích phân lần một cho sai số vận tốc b·t, tích phân lần hai cho sai số vị trí ½·b·t². Thời gian gấp đôi thì sai số gấp bốn, Δp(2t) = 4·Δp(t). Gyro cũng có bias: ước lượng 0,0114 rad/s trong đoạn đứng yên, cho trôi yaw 0,053 rad sau 4,6 s, tương đương khoảng 39,3° nếu kéo dài 60 s (`drift` trong `cp1_sensors.json`, `fig_cp1_drift.png`). Yaw chỉ tích phân một lần nên trôi tuyến tính theo t. Nhưng khi yaw sai, hướng của vận tốc cũng sai, nên sai số vị trí vẫn tích luỹ thêm.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 13,8–15,6 px theo u (LiDAR lệch sang trái so với camera; dv < 0,11 px) | Sai extrinsics ᴮT_L: LiDAR lắp xoay quanh trục đứng và dịch ngang so với calib | Ở S0 (không có ảnh hưởng của thời gian), fit Δu = a + b/Z trên 5 cọc ở Z = 5,7…29,7 m. Δu biến thiên từ −13,8 px (cọc gần) đến −15,6 px (cọc xa), tiến về a = −16,07 px khi Z → ∞, nên có cả lệch xoay (a ≠ 0) lẫn tịnh tiến (b = 12,8 px·m). Kết quả phân loại: `both`. Hình `fig_cp4_du_vs_Z.png` | θ = −1,151°, d = 2,52 cm (fit tuyến tính cho d ≈ 1,6 cm; quét lưới cho 2,52 cm); RMS tái chiếu trước/sau khi sửa: 15,06 / 0,056 px | Quét lưới (θ, d) cực tiểu RMS pixel ở S0, rồi đặt ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)) | File calib: `results/calib_corrected.json` (trường `T_B_L`), không sửa ᴮT_C theo quy ước của lab |
| Khi chạy: lệch 0,119 m ở 1,5 m/s và 0,061 m ở 0,75 m/s (dọc hướng chạy, với τ = 0) | Lệch thời gian τ: `scan_stamp` của driver LiDAR trễ hơn thời điểm bắt đầu quét thật | Lệch tỉ lệ với vận tốc: ở S1/S2 tỉ số độ dời là 1,95 ≈ 2 = 1,5/0,75. Đường cost theo τ: phẳng ở S0 (0,91–1,05 px), đáy nhọn ở S3 (tăng từ 1,64 lên 34,0 px khi τ lệch 20 ms). Hình `fig_cp5_cost.png` | τ = 79,25 ms; độ dịch ở S1/S2 = 0,119 / 0,061 m (cho τ_S1 = 79,5 ms, τ_S2 = 81,5 ms); sau khi bù τ còn 0,001 / 0,002 m. RMS pixel S1/S2/S3: 7,97 / 1,09 / 130,6 px khi τ = 0, giảm còn 1,01 / 0,92 / 1,24 px khi τ = 79,25 ms | Gán thời điểm đo cho từng điểm: t_point = scan_stamp − τ + t_rel. Nội suy pose tại t_point và tại t_meas của camera rồi chiếu (chuỗi slide 49). Deskew mỗi vòng quét. Camera dùng `t_meas`, không dùng `t_recv` | Driver/bộ gắn timestamp LiDAR (trừ τ ≈ 79 ms, hoặc dùng đồng bộ phần cứng PTP/PPS); bước ghép dữ liệu (nội suy pose theo timestamp từng điểm, dùng `camera_time` = `t_meas`) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. **Vì sao chỉ xác định được ᶜT_L:** mọi phép đo đều so điểm LiDAR với pixel camera, nên dữ liệu chỉ ràng buộc phép biến đổi giữa hai cảm biến, ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nếu thay ᴮT_L → G·ᴮT_L và ᴮT_C → G·ᴮT_C với một G bất kỳ thì ᶜT_L không đổi, nên mọi pixel chiếu ra giống hệt nhau. Ở đây odometry được coi là đúng và cọc chỉ đo bằng hai cảm biến này, nên không có quan sát nào độc lập với {B} để phân biệt hai trường hợp. Vì vậy lab quy ước giữ ᴮT_C và dồn toàn bộ sai số vào ᴮT_L. Muốn tách được thì cần thêm một tham chiếu trong {B}, ví dụ mốc đo bằng thước trên khung robot, hoặc so quỹ đạo của từng cảm biến với odometry (hand-eye calibration).
2. **Hình dạng đường cost** (`curves` trong `results/cp5_time.json`, hình `fig_cp5_cost.png`):
   - **S0 phẳng:** RMS chỉ đi từ 0,91 đến 1,05 px trên toàn dải −50…250 ms (cực đại 1,049 px ở 106 ms). Robot đứng yên nên pose ở mọi thời điểm như nhau, và việc dời τ không làm điểm dịch đi. Cực tiểu ở 2 ms chỉ là nhiễu.
   - **S2 đáy thoải:** cực tiểu 0,92 px ở 80 ms, nhưng ở −50 ms mới lên 1,40 px và ở 250 ms là 1,67 px. Ở 0,75 m/s, sai 100 ms chỉ dời 7,5 cm dọc hướng nhìn. Độ dời dọc trục quang chủ yếu đổi Z mà ít đổi u, v, nên cost tăng chậm.
   - **S1 dốc hơn S2 nhiều:** từ 1,01 px ở 78 ms lên 7,97 px ở 0 ms và 21,2 px ở 250 ms. Bỏ phần nền nhiễu (RMS = √(nền² + lệch²)), phần lệch do τ ở τ = 0 là khoảng 7,9 px ở S1 so với 0,59 px ở S2, tức khoảng 13 lần chứ không phải 2 lần như tỉ số vận tốc. Lý do là hình học: robot đi dọc trục quang, nên độ dời v·Δτ chủ yếu đổi Z, và độ dịch pixel ≈ f·X·v·Δτ/Z² (X là độ lệch ngang của cọc). Độ dịch này tăng rất nhanh khi cọc ở gần. Ở S1 robot đi sát qua các cọc: 139 cặp có Z < 5 m (gần nhất 1,34 m), riêng nhóm này có độ dịch RMS 19,5 px. Ở S2 cọc gần nhất còn cách 7,1 m. Nhóm Z = 15–40 m dịch 0,68 px ở S1 và 0,50 px ở S2, nên RMS của cả đoạn bị các cọc gần chi phối. Vận tốc chỉ giải thích được hệ số 2, phần còn lại là do tập cọc nhìn thấy trong từng đoạn khác nhau.
   - **S3 đáy nhọn:** từ 1,64 px ở 80 ms lên 34,0 px ở 100 ms (lệch 20 ms), 130,6 px ở 0 ms và 299 px ở 250 ms. Khi quay 90°/s, sai 1 ms tương ứng 0,09° yaw, khoảng 1,3 px với f ≈ 800 px. Phần xoay này như nhau với cọc gần và cọc xa; vì camera nằm trước tâm quay 0,3 m nên còn thêm một phần tịnh tiến ∝ 1/Z, lớn hơn ở cọc gần. Cực tiểu của tổng nằm ở 80 ms (lưới thô), quét mịn cho τ = 79,25 ms.
3. **Nếu chỉ có log đứng yên:** tìm được sai số hình học ᶜT_L (θ, d), vì ở S0 không có ảnh hưởng của thời gian. Ta cũng đo được bias gyro, tần số và jitter của các luồng. Không tìm được τ, vì đường cost ở S0 phẳng. Cũng không tìm được thành phần tịnh tiến dọc hướng nhìn và các lỗi chỉ lộ ra khi chuyển động (méo vòng quét). **Hiệu chuẩn lại sau va chạm** cần log gồm: (a) một đoạn đứng yên trước các vật mốc ở nhiều khoảng cách (gần và xa, như cọc ở 5–30 m) để tách θ khỏi d; (b) một đoạn quay tại chỗ, tốt nhất theo cả hai chiều, để đo τ chính xác (đáy cost nhọn); (c) một đoạn chạy thẳng ở hai tốc độ khác nhau để kiểm tra độ dời tỉ lệ với v (tỉ số ≈ 2) và xác nhận τ; (d) sau khi sửa, chạy lại cả ba đoạn và kiểm tra RMS < 1 px ở mọi đoạn, tường thẳng sau deskew.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 89,25 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 10,0 ms. **Giải thích:** với calib ban đầu, góc lệch θ = −1,15° (≈ 0,020 rad) chưa được sửa. Khi robot quay ở S3 với ω = 90°/s ≈ 1,571 rad/s, một lệch yaw cố định trông giống hệt lệch thời gian Δτ = θ/ω ≈ 0,020/1,571 ≈ 12,8 ms. S3 lại chi phối tổng cost (đáy nhọn nhất), nên bộ ước lượng bù lệch hình học bằng cách đẩy τ đi. Ước lượng τ riêng từng đoạn với calib ban đầu cho thấy riêng S3 đã cho 89,75 ms, tức lệch +10,5 ms. Con số 12,8 ms chỉ là cỡ và dấu; phần còn lại có hai nguyên nhân: (a) d = 2,5 cm chưa sửa cho Δu = f·d/Z ngược dấu với phần xoay, nên ở độ sâu trung vị của cọc trong S3 (khoảng 6,7 m) lệch tĩnh chỉ còn a + b/Z ≈ −16,07 + 12,83/6,7 ≈ −14,2 px thay vì −16,07 px (khoảng 88 %); (b) camera nằm trước tâm quay 0,3 m nên khi quay, mỗi ms sai τ còn sinh thêm một phần tịnh tiến ∝ 1/Z, làm mỗi ms "đắt" hơn khoảng 4 %. Kết hợp: 12,8 × 0,88 / 1,04 ≈ 10,8 ms, gần với 10,5 ms đo được. S1 và S2 cũng bị lỗi hình học ảnh hưởng mạnh: riêng S1 cho 63,5 ms, riêng S2 cho 246 ms (hỏng hẳn vì đáy quá thoải). Nhưng cost của S3 tăng nhanh hơn nhiều, nên S3 chi phối tổng và τ tổng cuối cùng lệch 10,0 ms. Đó là lý do phải sửa calib (CP4, dùng đoạn đứng yên) **trước** khi ước lượng τ: lỗi hình học không được sửa sẽ lẫn vào ước lượng thời gian.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)", ra `[0.45, -0.3]` thay vì `[0.1, 0.05]`. Kéo theo `test_backproject_roundtrip` và `test_ray_slide21` cũng fail | Lấy cx từ `K[1,2]` và cy từ `K[0,2]` (đảo chỗ). Với ảnh vuông thì cx = cy nên test ảnh vuông không phát hiện được | `x = (u − K[0,2])/K[0,0]`, `y = (v − K[1,2])/K[1,1]` |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)". Kéo theo `test_lidar_to_camera_slide36` (ra `[1, 1.2, 6.6]` thay vì `[1, 0.3, 5.7]`) | `out = T @ out` nhân bên trái, nên chain(A, B, C) thành C @ B @ A. Phép nhân ma trận không giao hoán | `out = out @ T`, giữ đúng thứ tự A @ B @ C |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)", ra `[10, 1, -0.5]` | Hàng thứ hai là `(1, 0, 0)`, tức y_B = +x_C. Đúng phải là y_B = −x_C (x camera sang phải, y body sang trái). Ma trận sai có det = −1, không phải phép xoay | Hàng hai thành `(−1, 0, 0)` |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)", ra `[1.03, 2.03]` thay vì `[1.0, 2.0]`. Kéo theo `test_estimate_tau`: "τ lệch quá 10 ms trên P1" (ước lượng 69,75 ms, đúng là 100 ms) và trên P2 (50 ms, đúng là 80 ms) | Dùng `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay cho `t_meas` (giữa lúc phơi sáng). Độ trễ này của camera bị trừ thẳng vào τ của LiDAR | `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** S0 lệch 13,8–15,6 px. Sai số do ᴮT_L, gồm cả xoay θ = −1,15° và dịch d = 2,5 cm. Sau khi sửa, RMS còn 0,056 px, chứng tỏ toàn bộ lệch khi đứng yên là do hình học.
2. **Đúng.** Với τ = 0, cọc ở S1 dời 0,119 m. Khi dùng τ = 79,25 ms, độ dời còn 0,001 m và RMS ở S1 giảm từ 7,97 xuống 1,01 px.
3. **Đúng.** Δu đổi từ −13,8 px (Z = 5,7 m) đến −15,6 px (Z = 29,7 m), khớp với a + b/Z: phần xoay a = −16,07 px không đổi, phần tịnh tiến b/Z = 12,8/Z px giảm theo 1/Z. Mình chưa đoán trước được là hai phần ngược dấu, nên cọc gần lệch *ít* hơn cọc xa. Ngoài ra fit tuyến tính cho d ≈ 1,6 cm, khác kết quả quét lưới (2,52 cm). Nguyên nhân chính không phải sai số ngẫu nhiên: θ là góc xoay quanh trục của LiDAR, còn camera nằm trước LiDAR 0,3 m. Một cọc cách camera Z thì cách LiDAR khoảng Z + 0,3, nên xoay θ làm cọc dịch ngang θ·(Z + 0,3) và Δu ≈ f·θ + f·θ·0,3/Z. Như vậy lệch xoay cũng góp vào số hạng 1/Z, làm d_fit ≈ d + 0,3·θ ≈ 2,52 − 0,60 ≈ 1,9 cm. Phần còn lại (khoảng 0,3 cm) do các cọc lệch ngang khỏi trục quang và do phi tuyến của phép chiếu. Quét lưới mô hình hoá đúng chuỗi biến đổi nên không bị ghép như vậy.
4. **Đúng.** Độ dời 0,119 m ở 1,5 m/s và 0,061 m ở 0,75 m/s, tỉ số 1,95 ≈ 2. Hai đoạn cho τ_S1 = 79,5 ms, τ_S2 = 81,5 ms, khớp nhau.
5. **Đúng một phần.** Kết luận S3 đo τ rõ nhất là đúng, nhưng lý do "cọc xa dịch càng nhiều" là sai: lệch do quay là lệch góc, nên độ dịch pixel gần như như nhau với mọi khoảng cách (khoảng 1,3 px mỗi ms), thậm chí cọc gần còn dịch thêm một chút do camera nằm trước tâm quay 0,3 m. S3 nhạy là vì lệch góc không bị chia cho Z, chứ không phải vì cọc xa. Đường cost của S3 nhọn nhất (1,64 → 34 px khi lệch 20 ms), S0 phẳng (0,91–1,05 px). Điều mình không lường trước là S2 thoải hơn mong đợi nhiều (1,40 px ở −50 ms), vì độ dời dọc trục quang làm pixel thay đổi rất ít.
6. **Đúng.** Encoder sai 0,26 m, IMU sai 28,76 m (bias tích phân hai lần), giữ GNSS cuối sai đúng 45,00 m, bằng cả quãng đường 30 s × 1,5 m/s. Trung bình IMU và encoder (14,5 m) còn tệ hơn encoder đơn lẻ, nên không thể trộn đều hai nguồn mà phải đánh trọng số theo độ tin cậy.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,141 / 0,017 m (`results/cp5_deskew.json`, đoạn S3, 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew đưa mọi điểm trong **một** vòng quét (100 ms) về cùng hệ {B} tại thời điểm đầu vòng t0, dựa trên pose nội suy tại thời điểm đo của từng điểm. Nhờ vậy nó sửa được méo do robot chuyển động trong lúc quét: khi quay 90°/s, robot xoay 9° trong một vòng nên tường bị cong, và deskew làm tường thẳng lại (14 cm → 1,7 cm). Deskew **không** sửa được: (a) sai số τ, vì nếu t0 sai thì cả vòng quét bị gán sai pose dù vẫn thẳng, và phải ước lượng τ riêng; (b) sai extrinsics ᴮT_L; (c) sai số của chính odometry hoặc nội suy (pose sai thì deskew cũng sai); (d) độ lệch giữa hai vòng quét khác nhau hoặc giữa LiDAR và ảnh camera, việc này cần bước đưa về mốc thời gian của camera (chuỗi slide 49); (e) vật thể tự chuyển động trong cảnh.

## 8. Giới hạn

- **Odometry được coi là đúng** (nhiễu 2 mm, 0,03°). Trên robot thật, odometry bánh xe bị trượt và trôi, nhất là khi quay tại chỗ, nên đoạn S3 (đoạn tốt nhất để đo τ) cũng là đoạn odometry kém nhất. τ đo được sẽ lẫn sai số odometry, và cần IMU/gyro hoặc SLAM để có pose tốt hơn.
- **τ không đổi.** Thực tế độ trễ có jitter và trôi theo tải CPU, mạng, đồng hồ không đồng bộ. Một τ hằng số chỉ là xấp xỉ, nên cần đồng bộ phần cứng (PTP/PPS) hoặc ước lượng τ định kỳ.
- **Điểm đã phân đoạn sẵn, cọc đứng yên với bán kính biết trước, camera phát hiện cọc không lỗi, méo ống kính bằng 0.** Trên dữ liệu thật phải tự phân đoạn và tự ghép cặp LiDAR với camera (có ghép nhầm, có outlier), có méo ống kính, và người đi bộ thì tự chuyển động. RMS < 1 px như ở đây sẽ không đạt được, mà cần ước lượng bền (robust) và nhiều dữ liệu hơn.
- **Chỉ có 2 bậc tự do extrinsics (θ yaw và d ngang).** Lệch thật có đủ 6 bậc (pitch, roll, cao độ, dọc trục). Ví dụ pitch sẽ gây dv, ở đây dv < 0,11 px nên bỏ qua được. Lệch ᴮT_C cũng không tách được khỏi ᴮT_L (mục 4.1).
- **Mặt đất phẳng, chuyển động phẳng (chỉ x, y, yaw).** Robot thật đi trên dốc hoặc ổ gà có pitch/roll, nên chuỗi biến đổi 2D chưa đủ.
- Vì vậy các kết luận định tính (xoay ↔ hằng số theo Z, tịnh tiến ↔ 1/Z, thời gian ↔ v và ω, cần quay để đo τ, phải sửa calib trước rồi mới đo τ) vẫn đúng. Còn các con số cụ thể (θ, d, τ, RMS) trên robot thật sẽ kém chính xác hơn và cần khoảng tin cậy.
