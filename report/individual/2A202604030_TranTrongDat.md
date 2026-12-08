# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Trần Trọng Đạt  ·  MSSV: 2A202604030  ·  Ngày: 08/12/2026

Số liệu lấy từ `results.json`, `results/*.csv` và `results/ground_choice.json`. Ghi số với 3–4 chữ số thập phân.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503, `xyz_p95_m` = 0.6909 (predictor `noisy`). Robot sai tối đa bao nhiêu mét với 95 % điểm? Vì sao phải nhân median khi chấm, và vì sao số sau median scaling không phải là độ chính xác khi chạy thật?

Với 95 % điểm, vị trí 3D sai không quá khoảng **0.69 m** (một nửa số điểm sai dưới 0.15 m), trong cảnh có độ sâu 1.4–9.0 m. Predictor `noisy` bị lệch tỉ lệ toàn cục (scale cần là 1.267): không căn thì AbsRel 0.20 và δ1 chỉ 0.50; nhân median thì AbsRel còn 0.042, δ1 = 1.0. Phải nhân median khi chấm vì camera đơn mắt không đo được tỉ lệ tuyệt đối, nên ta muốn đánh giá *hình dạng* độ sâu tách khỏi lỗi tỉ lệ. Nhưng hệ số median được tính **từ chính ground truth** của ảnh đang chấm. Khi chạy thật robot không có GT, nên con số 0.042 là cận dưới lạc quan; độ chính xác thật phụ thuộc vào nguồn tỉ lệ khác (LiDAR, stereo, IMU, chiều cao camera…) và sai số của nguồn đó, cùng việc tỉ lệ có thể trôi giữa các khung.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9430 |
| lsq_depth | 0.0786 | 0.9240 |
| lsq_disparity | 0.0397 | 1.0000 |

Vì sao `lsq_disparity` tốt hơn? Mô hình metric cần căn chỉnh thế nào?

Predictor `relative` trả về **disparity tương đối** (tỉ lệ với 1/depth) đã bị biến đổi affine: `d_pred = s·(1/z) + t`. Median (chỉ scale) và `lsq_depth` (scale + shift trên depth) đều giả định sai không gian: một shift trong không gian 1/z trở thành biến dạng phi tuyến trên depth, nên không khớp được — AbsRel vẫn 0.12 / 0.079. `lsq_disparity` khớp scale + shift đúng trong không gian disparity, đúng mô hình sinh ra dữ liệu, nên AbsRel giảm xuống 0.0397 (ngang `noisy` sau căn chỉnh) và δ1 = 1.0. Mô hình metric (đầu ra là mét) chỉ cần căn scale trên depth (median hoặc `lsq_depth`), lý tưởng là scale ≈ 1; mô hình affine-invariant như Depth Anything / MiDaS cần căn scale + shift trên disparity.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 | 0.0399 | 0.6944 |

Mật độ thấp nhất chấp nhận được? Vì sao kết luận có thể không giữ trên dữ liệu thật?

Chỉ có 2 tham số (scale, shift) cần ước lượng, nên ngay cả 1.88 % pixel (mỗi 24 hàng, ~1 300 điểm/khung) vẫn đủ: AbsRel chỉ tăng 0.0002 và `xyz_p95` gần như không đổi (0.693 → 0.694 m). Trong bài này mức 1.9 % là chấp nhận được. Trên dữ liệu thật kết luận có thể sai vì: (1) LiDAR và camera lệch calib/đồng bộ thời gian nên điểm chiếu vào sai pixel, nhất là ở biên vật; (2) LiDAR có nhiễu, phản xạ kém trên kính/bề mặt tối, và bị che khuất do khác vị trí gắn; (3) điểm LiDAR tập trung ở dải giữa ảnh và bị giới hạn tầm, không phủ trời/xa; (4) lỗi của mô hình thật không phải affine toàn cục mà thay đổi theo vùng, nên 2 tham số không sửa được và cần nhiều điểm phân bố đều hơn.

## 3. Ngưỡng mặt đường

Số trung bình trên seed 0–4 (sweep; các cột này không phụ thuộc `eps`).

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9960 | 0.0761 | 0.5871 |
| 0.3 | 1.0000 | 0.1287 | 0.9798 |

Nhận xét đánh đổi. Ngưỡng nào chấp nhận được cho robot phải tránh vật thấp?

Ngưỡng càng lớn thì RANSAC gán càng nhiều điểm là mặt đường: `ground_recall` tăng từ 0.967 lên 1.000 (ít điểm đường lọt vào clustering → ít box giả), nhưng cái giá là điểm của vật bị nuốt vào mặt đường: `object_points_lost` tăng 0.027 → 0.129, và đặc biệt `low_obstacle_points_lost` tăng 0.229 → 0.980 — ở 0.3 m gần như mọi vật thấp (lề, gờ, hộp nhỏ) biến mất. Với robot phải tránh vật thấp, chỉ **0.1 m** là chấp nhận được (vẫn mất 23 % điểm vật thấp); 0.15 m đã mất 44 %. Thà chịu thêm box giả từ mặt đường gồ ghề còn hơn bỏ sót chướng ngại.

## 4. DBSCAN và box

Số box mỗi khung so với số box nhãn. Khi nào DBSCAN gộp hoặc tách vật? `eps` nên đổi theo khoảng cách thế nào?

Với cấu hình mặc định (0.15, 0.6) trên seed 5–9, pipeline sinh **38.2 box/khung trong khi chỉ có 9.2 box nhãn** (154 FP so với 37 TP), nên recall cao (0.804) mà precision thấp (0.194). Nguyên nhân: điểm mặt đường còn sót lại (gồ ghề, dốc nhẹ không nằm trong ngưỡng) và mảnh vụn của vật bị tách tạo thành rất nhiều cụm nhỏ ≥ `min_points`. DBSCAN **gộp** hai vật khi khoảng cách giữa chúng nhỏ hơn `eps` hoặc có một chuỗi điểm nối (ví dụ điểm đường sót lại làm cầu nối) — thường xảy ra ở gần, nơi điểm dày. DBSCAN **tách** một vật khi khoảng hở giữa các vòng quét lớn hơn `eps`, khi vật bị che một phần, hoặc ở xa nơi điểm thưa — sweep cho thấy ở threshold 0.1, eps 0.6 sinh tới 82.2 box/khung. Vì khoảng cách giữa các tia LiDAR tăng gần tuyến tính theo tầm (≈ r·Δθ), `eps` nên tăng theo khoảng cách, ví dụ `eps(r) = eps0 + k·r` hoặc tỉ lệ với độ phân giải góc × r, hoặc chia vùng theo tầm với eps khác nhau.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

Cấu hình chọn theo tiêu chí `xyz_p95_m` thấp nhất với độ phủ ≥ 0.8 trên seed 0–4.

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

Vì sao ảnh không kết cấu hỏng? Vì sao RMSE và p95 xếp hạng `nearest`/`linear` ngược nhau, và robot nên tin chỉ số nào?

SGBM tìm disparity bằng cách so khớp block cường độ giữa ảnh trái và phải. Trên vùng màu phẳng, mọi vị trí dọc đường epipolar có chi phí khớp gần như bằng nhau nên kết quả khớp tùy ý; bộ lọc uniqueness chỉ loại được một phần (độ phủ giảm 0.89 → 0.77), phần còn lại là disparity sai. Do depth = f·B/d, sai disparity nhỏ ở vùng xa thành sai depth lớn: AbsRel tăng từ 0.043 lên 0.288 và `xyz_p95` từ 0.67 m lên 4.73 m. Trên TUM, `linear` nội suy trơn nên sai số trung bình nhỏ hơn (RMSE thấp hơn ở cả 3 mức), nhưng ở biên vật nó nội suy *giữa* tiền cảnh và hậu cảnh, tạo ra các điểm "bay" giữa không trung — đúng phần đuôi 5 % lớn nhất, nên p95 của `linear` gấp đôi `nearest` (0.262 so với 0.142 ở 1 %). `nearest` có nhiều sai số nhỏ do bậc thang nhưng giữ biên sắc. Robot tránh va chạm nên tin **xyz_p95** (đuôi sai số): một điểm ma giữa đường có thể gây phanh gấp hoặc che khuất chướng ngại thật, còn RMSE bị chi phối bởi trung bình và che giấu các lỗi biên đó.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.1 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |

Tham khảo: cấu hình F1 cao nhất trên seed 0–4 (0.3, 0.8) cho F1 0.6116 trên seed 5–9 nhưng `low_obstacle_points_lost` = 0.9237.

Lý do chọn, và một rủi ro khi chuyển sang dữ liệu thật.

Tôi **không** chọn cấu hình F1 cao nhất (0.3, 0.8): F1 tăng chủ yếu vì vật thấp bị coi là mặt đường nên ít box giả, nhưng robot mất 92 % điểm vật thấp — không an toàn. Tôi chọn `threshold = 0.1` (mất ít điểm vật thấp nhất: 0.229 trên seed 0–4, 0.273 trên seed 5–9, so với 0.455 của mặc định), và trong ba giá trị eps ở ngưỡng này thì `eps = 0.4` cho F1 cao nhất trên seed 0–4 (0.231) và ít box nhất (34.0/khung, so với 82.2 ở eps 0.6). Đánh đổi: precision vẫn thấp và recall trên seed 5–9 giảm còn 0.630 vì eps nhỏ dễ tách vật ở xa; cần bước sau (lọc box theo kích thước/số điểm, theo dõi qua thời gian) để giảm box giả. Rủi ro khi sang dữ liệu thật: mặt đường thật không phẳng (dốc, lề, ổ gà), nên một mặt phẳng RANSAC với ngưỡng 0.1 m sẽ để lọt nhiều điểm đường làm box giả, hoặc ngược lại nuốt vật thấp ở vùng dốc; mật độ LiDAR thật cũng khác dữ liệu tổng hợp nên eps cố định 0.4 có thể tách vụn vật ở xa — cần ước lượng mặt đường theo vùng (ví dụ Patchwork) và eps thay đổi theo khoảng cách, rồi tinh chỉnh lại trên dữ liệu có nhãn thật.

## Bonus (nếu làm)

Không làm.

## Dùng AI

Dùng ChatGPT để gợi ý code, bản thân đọc chạy test và debug.
Dùng Claude Code để tổng hợp số liệu từ results.json / CSV vào bảng, chạy các test hypeparameter khác nhau và hỗ trợ soạn phần giải thích.
