# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Claude Opus 5.5, Anthropic), agent chạy trong terminal | Đọc đề và tài liệu của repo; viết mã cho 21 TODO trong `starter/`; tìm và sửa 4 lỗi B1–B4 dựa trên thông báo test; chạy `run.py check`, `run.py all`, `evaluate.py`; soạn nháp `REPORT.md` và `REFLECTION.md` từ số liệu trong `results/` | Bản đầu của `estimate_tau` gọi `tau_cost` hai lần cho mỗi điểm lưới (một lần lấy SSE, một lần lấy số cặp). Kết quả vẫn đúng nhưng chậm gấp đôi, nên đã sửa lại để gom (sse, rms, rms từng đoạn) trong một lần gọi. Ở CP5, lần chạy đầu `estimate_tau` cho τ lệch đúng 30 ms trên P1, P2. Con số này trùng với độ trễ `t_recv − t_meas`, từ đó chỉ ra lỗi nằm ở B4 chứ không phải ở mã nội suy. **AI giải thích sai trong bản nháp báo cáo**, phát hiện khi cho một agent review độc lập chấm lại rồi tự chạy kiểm chứng: (1) ghi đường cost S0 nằm trong "0,91–0,99 px" trong khi `cp5_time.json` có cực đại 1,049 px; bản nháp đã không kiểm giá trị lớn nhất. Lỗi này là lỗi "số khác results", đã sửa thành 0,91–1,05 px. (2) Giải thích τ theo calib ban đầu lệch 10 ms thay vì 12,8 ms là do "S1, S2 kéo τ về". Ước lượng τ riêng từng đoạn cho thấy sai: riêng S3 đã lệch +10,5 ms, S1 lệch −16 ms, S2 hỏng hẳn. (3) Giải thích S1 dốc hơn S2 "vì vận tốc gấp đôi", trong khi phần lệch do τ ở S1 lớn hơn khoảng 13 lần. Phân tích theo Z cho thấy nguyên nhân là S1 có cọc rất gần (Z < 5 m). (4) Giải thích d_fit 1,6 cm khác 2,52 cm "vì f·d/Z là xấp xỉ"; thực ra θ ghép vào số hạng 1/Z qua tay đòn 0,3 m giữa LiDAR và camera. Cả bốn chỗ đã sửa trong báo cáo, kèm số đo kiểm chứng. |

Kết quả đã tự kiểm chứng: dùng ví dụ trong slide để kiểm tra tay. (720; 400) với Z = 10 cho lại (1; 0,5; 10). ᴸp = (6; −1; −0,6) qua ᶜT_L cho (1; 0,3; 5,7) (`results/cp3_frames.json`). Kiểm tra `inv_T(T) @ T = I` trên ma trận ngẫu nhiên. Với CP4 và CP5, đối chiếu chéo các phép đo độc lập: τ từ đường cost (79,25 ms) khớp với τ suy từ độ dời ở S1 (79,5 ms) và S2 (81,5 ms) trong `world_shift`, và tỉ số độ dời 1,95 ≈ 1,5/0,75. Sau khi sửa calib, RMS ở S0 giảm từ 15,06 px xuống 0,056 px. Cuối cùng chạy `python evaluate.py` trên log công khai P1, P2 (có đáp án): đạt 70/70.

## Việc tốn nhiều thời gian nhất

CP5, đặc biệt là chuỗi biến đổi trong `project_center_at_camera_time`: {L} → {B} lúc t_point → {W} → {B} lúc t_cam → {C}. Chiều ngược {W} → {B} cần Rᵀ chứ không phải R, và với dữ liệu dạng batch phải dùng `einsum` với chỉ số "nji" để áp Rᵀ cho từng điểm. Ngoài ra, việc hiểu vì sao τ theo calib ban đầu lệch 10 ms so với τ theo calib đã sửa (lệch yaw θ khi quay với ω trông giống lệch thời gian θ/ω) cũng mất thời gian.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp của mỗi driver là **thời điểm đo** hay **thời điểm nhận**, và đồng hồ của các cảm biến có được đồng bộ không (PTP/PPS hay đồng hồ riêng). Cách làm: cho robot quay tại chỗ trước vật mốc rồi vẽ đường cost theo τ. Nếu cực tiểu không ở 0 thì có độ trễ cần bù trong driver. Trước đó phải hiệu chuẩn extrinsics bằng log đứng yên, vì lệch góc chưa sửa sẽ lẫn vào τ (≈ 10 ms trên log của mình).
