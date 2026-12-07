# Stretch

Đã làm ST2 (+5) và ST3 (+3). Chưa làm ST1 vì cần tải bộ dữ liệu nuScenes-mini (phải đăng ký tài khoản và đồng ý giấy phép CC BY-NC-SA) và cài thêm `nuscenes-devkit`, không có trong `.venv` của lab.

## ST2 · Ước lượng τ bằng cross-correlation, không dùng camera

**Mã:** `stretch/xcorr_offset.py`. **Kết quả:** `results/stretch_ST2.json`, `results/fig_stretch_ST2.png`.
**Chạy:** `python stretch/xcorr_offset.py data/my_log tests/fixtures/P1 tests/fixtures/P2`

**Phương pháp:**
1. Tường cố định trong {W}. Trong mỗi vòng quét, fit đường thẳng qua các điểm tường (label 0) trong {L} bằng PCA để lấy góc φ_L. Robot quay +ψ thì tường quay −ψ trong {L}, nên yaw-rate từ LiDAR là ω_L = −Δφ_L/Δt giữa hai vòng quét liên tiếp.
2. Robot quay trong lúc quét (9° mỗi vòng ở 90°/s) làm tường bị cong, nên góc PCA của điểm thô không ứng với một thời điểm rõ ràng. Mình deskew từng vòng bằng yaw-rate ước lượng từ **chính LiDAR**: xoay điểm i một góc ω·t_rel[i], ước lượng ω từ góc các vòng kề nhau, lặp 3 lần, không dùng odom. Sau khi deskew, góc ứng với đầu vòng quét thật, tức thời điểm `scan_stamp − τ`.
3. Yaw-rate odom được lọc bằng cùng sai phân (ψ(t + Δt/2) − ψ(t − Δt/2))/Δt để hai chuỗi có cùng đáp ứng tần số.
4. Với mỗi τ trên lưới −50…250 ms (bước 1 ms, sau đó quét mịn bước 0,05 ms), tính hệ số tương quan chuẩn hoá giữa ω_L và ω_odom lấy tại `scan_stamp − τ`, rồi chọn τ cho tương quan lớn nhất.

**Kết quả:**

| Log | τ cross-correlation (ms) | So sánh |
|---|---|---|
| my_log (MSHV của mình) | 82,85 | `estimate_tau` (camera, calib đã sửa) = 79,25 ms, chênh +3,6 ms; `estimate_tau` với calib ban đầu = 89,25 ms |
| P1 (công khai, chỉ để kiểm chứng) | 102,75 | đáp án 100 ms, chênh +2,75 ms |
| P2 (công khai, chỉ để kiểm chứng) | 83,10 | đáp án 80 ms, chênh +3,1 ms |

Trên cả ba log, phương pháp đạt ngưỡng 10 ms của lab mà không cần camera. Có một độ lệch hệ thống khoảng +3 ms. Bản đầu (chưa deskew, gán góc cho thời điểm trung bình của các điểm tường) lệch +8,4 ms trên P1 và +1,4 ms trên P2. Thêm bước deskew làm độ lệch nhỏ đi và ổn định hơn. Phần +3 ms còn lại nhiều khả năng do deskew giả sử ω không đổi trong một vòng quét, điều không đúng ở hai đoạn tăng tốc và giảm tốc góc (đầu và cuối S3).

**Ưu điểm so với `estimate_tau`:** phép đo dựa trên **đạo hàm** của góc, nên lệch lắp đặt θ (một hằng số cộng vào góc) và độ lệch d đều biến mất. Kết quả không phụ thuộc calib. Ngược lại, `estimate_tau` với calib chưa sửa bị lệch 10 ms (mục 4.4 của REPORT). Phương pháp cũng không cần camera.

**Vì sao chỉ dùng được khi robot quay:** khi chạy thẳng, yaw không đổi nên ω_odom ≈ 0. Tịnh tiến cũng không làm đổi góc của tường, nên ω_L ≈ 0. Hai chuỗi chỉ còn nhiễu: độ lệch chuẩn khoảng 0,05°/s với LiDAR và 0,27°/s với odom, không có tín hiệu chung để khớp. Thử cùng phương pháp chỉ trên S0–S2 (`straight_only` trong JSON, hình bên phải): hệ số tương quan chỉ nằm trong khoảng −0,22…0,19, và đỉnh rơi ngẫu nhiên ở 225 ms (my_log), 20 ms (P1), 215 ms (P2). Khi có S3, tương quan đạt 0,9999. Ngay cả trong S3, thông tin về τ chủ yếu đến từ hai đoạn ω thay đổi: lúc bắt đầu và lúc kết thúc quay. Ở giữa S3, ω gần như không đổi nên dời τ không làm thay đổi chuỗi. Vì vậy đỉnh tương quan khá rộng (0,9999 ở đỉnh, 0,992 khi lệch khoảng 130 ms) và nhạy với nhiễu. Một bài hiệu chuẩn tốt nên quay qua lại nhiều lần với gia tốc góc lớn thay vì quay đều.

**Giới hạn:** cần một bề mặt phẳng (tường) nhìn thấy ở mọi vòng quét; tường bị che hoặc có nhiều mặt phẳng thì phải tách ra trước. Odom được coi là đúng, trong khi trên robot thật yaw từ bánh xe khi quay tại chỗ kém chính xác, nên nên dùng gyro của IMU làm chuỗi tham chiếu.

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng

**Mã:** `stretch/calib_coverage.py`. **Kết quả:** `results/stretch_ST3.json`, `results/fig_stretch_ST3.png`.
**Chạy:** `python stretch/calib_coverage.py` (khoảng 40 s).

**Mô phỏng:** chỉ dùng numpy, không dùng OpenCV.
- **Camera thật:** ảnh 1280×720, fx = fy = 800, (cx, cy) = (640, 360), méo xuyên tâm k1 = −0,25, k2 = 0,08.
- **Bàn cờ và ảnh:** bàn cờ 9×6 góc, ô 4 cm, cách camera 0,6–1,2 m. Mỗi lần hiệu chuẩn dùng 12 ảnh, nhiễu phát hiện góc σ = 0,3 px.
- **Hai cách chụp:**
  - Cách A "giữa ảnh": tâm bàn cờ chỉ nằm trong 20 % giữa ảnh, bàn gần như song song mặt ảnh (nghiêng ≤ 5°).
  - Cách B "phủ đều": tâm bàn cờ rải từ 12 % đến 88 % ảnh, nghiêng tới 35°.
- **Hiệu chuẩn:** tự viết Levenberg–Marquardt trên 6 tham số intrinsics (fx, fy, cx, cy, k1, k2) và 6 bậc pose của từng ảnh, giống bước tối ưu cuối của phương pháp Zhang. Khởi tạo với f lệch 15 % và k = 0. Lặp 30 lần cho mỗi cách.
- **Kiểm tra độc lập:** 8 ảnh phủ đều không dùng để hiệu chuẩn. Giữ intrinsics đã ước lượng, chỉ fit lại pose, rồi đo RMS. Ngoài ra đo sai số chiếu một tia ở góc ảnh (40, 40) px.

**Kết quả** (trung vị trên 30 lần; p95 là phân vị 95 của giá trị tuyệt đối):

| | A. giữa ảnh | B. phủ đều |
|---|---|---|
| RMS tái chiếu trên ảnh hiệu chuẩn | **0,410 px** | **0,412 px** |
| \|sai số fx\|, p95 | **7,86 %** (khoảng 63 px) | **0,77 %** |
| σ(fx) bộ giải tự báo từ (JᵀJ)⁻¹ | 4,52 % | 0,31 % |
| \|sai số cx\|, p95 | 6,2 px | 5,1 px |
| k1, p95 của \|k1\| (thật −0,25) | 0,282 | 0,254 |
| k2, p95 của \|k2\| (thật 0,08) | 0,187 | 0,084 |
| RMS trên ảnh kiểm tra phủ đều | 0,56 px (p95 1,10 px) | 0,41 px (p95 0,43 px) |
| Sai số chiếu ở góc ảnh (40, 40) | **35 px** (p95 104 px) | 3,9 px (p95 8,2 px) |

**Nhận xét:**
1. **Hai cách cho RMS như nhau (0,41 px, đúng bằng mức nhiễu σ·√2 = 0,42 px), nhưng sai số f khác nhau 10 lần.** RMS chỉ cho biết mô hình khớp với *những điểm đã dùng để fit*. Ở cách A, bàn cờ gần như song song mặt ảnh nên ảnh của bàn cờ có kích thước ≈ f·S/Z: tăng f và đẩy bàn ra xa (tăng Z) cho cùng một ảnh. f và Z gần như không tách được. Phần méo k1, k2 cũng chỉ được ràng buộc ở bán kính nhỏ, nên lẫn với f. Bộ giải vẫn tìm được một tổ hợp (f, k, pose) khớp các điểm trong vùng giữa với RMS bằng nhiễu, dù f sai tới 8 %.
2. **Lỗi lộ ra ở vùng chưa có dữ liệu.** Với intrinsics của cách A, tia ở góc ảnh lệch 35 px (trung vị) và có lần tới 104 px, vì mô hình méo bị ngoại suy ra ngoài vùng đã thấy. Trên robot, đây chính là các cọc hoặc người ở mép ảnh.
3. **Cách phát hiện:** (a) đo RMS trên một bộ ảnh kiểm tra phủ đều mà không dùng để hiệu chuẩn (0,56 so với 0,41 px; p95 1,10 so với 0,43 px); (b) xem độ bất định σ(f) mà bộ giải báo (4,5 % so với 0,3 %), lớn hơn hẳn so với mức RMS gợi ý; (c) vẽ độ phủ của các góc bàn cờ trên ảnh (hình bên phải).
4. **Áp vào lab:** lab dùng K cho sẵn với `dist` bằng 0. Nếu K sai vài % theo kiểu cách A, phép chiếu LiDAR → ảnh ở CP4 sẽ có thêm Δu ∝ Δf·X/Z, tăng dần ra mép ảnh. Sai số này có thể bị nhầm thành lệch extrinsics θ. Vì vậy cần hiệu chuẩn camera với bàn cờ phủ đều và nghiêng nhiều góc *trước* khi chẩn đoán extrinsics.

**Giới hạn của mô phỏng:** phát hiện góc được giả sử không có outlier, mô hình méo đúng dạng thật (chỉ k1, k2), pose khởi tạo gần đúng thay cho bước khởi tạo tuyến tính của Zhang, và "phủ đều" chưa phủ tới sát góc ảnh. Trong thực tế, mô hình méo sai dạng còn làm vấn đề nặng hơn.
