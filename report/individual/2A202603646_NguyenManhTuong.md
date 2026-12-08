# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Nguyễn Mạnh Tường · MSSV: 2A202603646 · Ngày: 08/12/2026

Số đo lấy từ các file kết quả đã sinh trong `src/robot`, làm tròn bốn chữ số thập phân, dùng dấu chấm. Bảng tuning là seed 0–4; kết quả LiDAR/stereo cuối là seed 5–9. Các hằng số mô phỏng được dẫn riêng từ mã; mức an toàn đề xuất không phải số đo thực nghiệm.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Nguồn: `results.json → depth.predictors.noisy.rows`.

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503 m, `xyz_p95_m` = 0.6909 m (`depth.predictors.noisy.xyz_after_lsq`). Nghĩa là khoảng 95% điểm có sai số không quá **0.6909 m sau căn chỉnh oracle** bằng GT của chính ảnh; phần đuôi còn lại có thể sai hơn.

Predictor trong `perc3d/predict.py` nhân depth với 0.8, kèm nhiễu tương đối σ = 0.05. Vì vậy hệ số bù lý tưởng là `1 / 0.8 = 1.25`; scale median thực đo 1.2671 xấp xỉ giá trị này, còn lệch do nhiễu và phân bố pixel. Công thức chấm là `scale = median(GT) / median(pred)`. Median scaling tách lỗi thang đo khỏi lỗi cấu trúc, phù hợp giao thức monodepth2/KITTI cho mô hình đơn ảnh không có scale tuyệt đối.

Tuy nhiên, robot vận hành không có GT dày của ảnh hiện tại để tính median hay fit oracle. Hàng `none` mới phản ánh đầu ra chưa căn: AbsRel 0.2000, tức trung bình sai khoảng 20 % khoảng cách (≈ 0.4 m ở vật cách 2 m). Muốn dùng mét thật phải căn bằng cảm biến độc lập, chẳng hạn LiDAR thưa, rồi kiểm chứng lại.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

Nguồn: `results.json → depth.predictors.relative.rows`.

Trong `predict.py`, đầu ra `d = a / depth + b`, tức affine trên disparity. Đổi về depth cần `z = 1 / (s·d + t)`; đây không phải affine trên depth. Median chỉ nhân scale; `lsq_depth` chỉ fit scale/shift sau nghịch đảo nên đều còn sai số hệ thống. `lsq_disparity` khớp đúng mô hình sinh dữ liệu: AbsRel 0.0397, ngang predictor `noisy` sau căn (median 0.0419, lsq_depth 0.0405), tức chỉ còn lại nhiễu ngẫu nhiên σ = 0.05 chứ không còn sai số hệ thống.

Mô hình metric đã ra mét nên dùng `none` trực tiếp; median chỉ dùng khi đánh giá có GT hoặc hiệu chuẩn scale bằng cảm biến ngoài. Bonus Metric-Indoor có hàng `none`: AbsRel 0.2489, RMSE 1.0621 m, δ1 0.4346; không được thay bằng số oracle khi mô tả vận hành.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.9766 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.5391 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.7630 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.8750 | 0.0399 | 0.6944 |

Nguồn: `results.json → sparse_align.table[predictor=relative]`, đối chiếu `results/sparse_sweep.csv`; `% pixel = anchor_fraction × 100` trên toàn ảnh, kể cả hàng `gt_dense`.

**Mật độ thấp nhất chấp nhận trong mô phỏng là 1.8750%**: AbsRel và p95 gần bằng `gt_dense`. Chỉ hai tham số s,t cần ước lượng; nhiễu độc lập từng pixel được trung bình hóa tốt. Dữ liệu thật có điểm LiDAR dồn vào vài hàng/vùng, thiếu phủ dải sâu, nhiễu tương quan, sai lệch ngoài affine và lệch thời gian/calib. TUM nearest có p95 ở 1% lớn `0.1414 / 0.0329 = 4.2972` lần ở 10% (tỉ lệ tính từ số gốc); bonus HF gần như bão hòa theo mật độ. Tôi đề xuất **≥5%**, rồi kiểm lại trên dữ liệu thật; đây là mức dự phòng, chưa được xác nhận cho robot thật.

## 3. Ngưỡng mặt đường

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

Nguồn: `results.json → sweep.table`, trung bình seed 0–4. Tôi đã đối chiếu từng seed trong `results/sweep.csv`: cả ba cột bằng nhau ở mọi `eps` với cùng threshold. Vì RANSAC tách đất trước DBSCAN, thay eps không đổi mask đất; bảng lấy đại diện eps = 0.4.

Tăng threshold giúp `ground_recall` tăng, giảm mảnh mặt đường còn sót thành cụm giả; đồng thời xóa nhầm thêm điểm xe/người và vật thấp. Ở threshold 0.3, low lost = 0.9798, tức gần hết điểm vật thấp biến mất. Các vật này vẫn nguy hiểm dù không có box nhãn, nên F1 detection không thể đại diện đầy đủ cho an toàn.

Tôi chấp nhận **threshold 0.1 m** cho robot phải tránh vật thấp. Vật thấp trong `perc3d/data.py` cao 0.2–0.35 m; ngưỡng cần nhỏ hơn hẳn chiều cao thấp nhất. Nhiễu độ nhám mặt đường có σ = 0.03 m, nên `0.1 / 0.03 ≈ 3.3σ`, xấp xỉ ba sigma, vẫn giữ ground recall 0.9665. Đây là đánh đổi có cơ sở trên dữ liệu tuning, chưa bảo đảm giữ được mọi vật thấp ở dữ liệu thật.

## 4. DBSCAN và box

Ở threshold 0.15, số liệu tuning seed 0–4 như sau; trung bình nhãn là 7.6 box/khung, tính `sum(truth của seed 0–4) / 5` từ `results/sweep.csv` tại cùng threshold/eps, không cộng lặp các cấu hình.

| eps | recall | boxes_per_frame | mean_iou |
|---|---|---|---|
| 0.4 | 0.6316 | 23.6000 | 0.4537 |
| 0.6 | 0.7105 | 41.8000 | 0.4707 |
| 0.8 | 0.7105 | 37.2000 | 0.4780 |

Nguồn: `results.json → sweep.table[threshold=0.15]`. Mặc định trên held-out có 38.2 box/khung so với 9.2 box nhãn (`ground_default_heldout.summary`). Cột, tường, vật thấp không có nhãn, mảnh đất sót và một vật bị chia nhiều cụm đều sinh FP. Vì eps lớn còn biến điểm noise thành cụm đủ điểm nên số box không nhất thiết giảm đơn điệu khi tăng eps.

DBSCAN gộp vật khi eps vượt khoảng hở và có chuỗi điểm nối, như người sát xe hoặc cột sát tường. Nó tách vật nếu eps nhỏ hơn khoảng cách giữa các vòng quét ở xa, có che khuất hoặc mất 8 % điểm (`data.py` dropout). Box thẳng trục ôm xe xoay, chỉ quan sát được phần mặt xe, nên mean IoU ở bảng chỉ quanh 0.4537–0.4780; vì vậy bài dùng ngưỡng BEV IoU 0.3 thay vì 0.5.

Khoảng cách điểm kề xấp xỉ `r·Δθ`, với Δθ tính bằng radian. Từ `data.py`: phương vị Δθ = 0.4°; giữa vòng `Δφ = (2.0 − (−24.8)) / (64 − 1) = 26.8 / 63 ≈ 0.4254°`.

| r (m, khoảng cách khảo sát) | r·Δθ phương vị (m) | r·Δφ giữa vòng (m) |
|---|---|---|
| 10 | 0.0698 | 0.0742 |
| 20 | 0.1396 | 0.1485 |
| 40 | 0.2793 | 0.2970 |

Các ô tính bằng `r × góc_độ × π / 180`, dùng góc gốc trước làm tròn. Nên dùng `eps(r) = max(eps0, k·r·Δθ)` với k hiệu chỉnh trên tuning, hoặc DBSCAN trong tọa độ cầu/range image, để chịu được mật độ giảm theo khoảng cách.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

Nguồn: `results.json → stereo.best_on_tuning_seeds`, `best_heldout`, `flat_colour_heldout`.

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1453 / 0.1414 | 0.0922 / 0.0539 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

Nguồn: `results.json → tum.table`, đối chiếu `results/tum.csv`. Chỉ chấm pixel GT hợp lệ không được dùng làm đầu vào thưa; p95 trong bảng là trung bình p95 từng khung, không phải p95 gộp mọi pixel.

**Chọn SGBM numD = 32, block = 7**: p95 nhỏ nhất trong cấu hình coverage ≥ 0.8 trên seed 0–4. Tại block 7, numD 16 có coverage 0.9234 nhưng p95 0.7913 m: `z_min = f·B/16 = 207.8461 × 0.12 / 16 = 1.5588 m`, vật gần hơn dễ sai. NumD 48 mất dải trái 48 px, coverage còn 0.8456, p95 0.6865 m. Cấu hình chọn có `z_min = f·B/32 = 0.7794 m` (tính từ f,B gốc). Tại numD 32, block 3/5/7/9 có p95 lần lượt 0.7415/0.6927/0.6845/0.6995 m (`stereo.table`, đối chiếu `stereo_sweep.csv`): block 7 cân bằng nhiễu cửa sổ nhỏ và mờ mép cửa sổ lớn.

Mặt màu phẳng có chi phí khớp gần bằng nhau dọc hàng: SGBM nhập nhằng rồi đoán/nội suy theo smoothness, khiến p95 4.7306 m dù coverage còn 0.7721. Coverage không bảo đảm đúng sâu.

Trên TUM, linear trung bình hóa tốt mặt phẳng trơn nên RMSE thấp hơn, nhưng bắc cầu qua biên vật tạo điểm bay giữa tiền/hậu cảnh. Nearest giữ bước nhảy nên p95 nhỏ hơn ở cả ba mật độ. Robot nên ưu tiên **p95 kèm kiểm tra đuôi lỗi**: điểm sai lớn dễ tạo vật cản ma hoặc che vật thật; RMSE trung bình có thể giấu rủi ro này, còn p95 vẫn bỏ sót phần đuôi xấu nhất.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.1 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |

Nguồn: hàng mặc định từ `results.json → ground_default_heldout.summary/settings`; hàng chọn từ `results/ground_choice.json → summary/settings`.

Tôi chọn **chỉ bằng seed 0–4** với tiêu chí đặt trước: `low_obstacle_points_lost ≤ 0.25`, rồi tối đa hóa F1 trong các cấu hình đạt điều kiện. Chỉ threshold 0.1 thỏa, low lost 0.2286; threshold 0.15 đã là 0.4390. Với threshold 0.1, F1 của eps 0.4/0.6/0.8 lần lượt 0.2308/0.1203/0.1385, nên lấy eps 0.4.

Cấu hình F1 tuning cao nhất là threshold 0.3/eps 0.8, F1 0.5045, nhưng bị loại vì low lost 0.9798, gần xóa hết vật thấp. **Không dùng seed 5–9 để chọn.** Trên held-out, cấu hình tôi chọn có F1 và recall thấp hơn mặc định; đó là giá trả để giữ điểm vật thấp. Low lost held-out 0.2734 còn vượt mức ràng buộc tuning, nên chưa thể coi là bảo đảm an toàn. FP có thể giảm bằng phân loại/box xoay ở bước sau; điểm đã xóa thì không lấy lại được.

Với KITTI/VinFast, dốc, lề và ramp làm một mặt phẳng RANSAC toàn cục sai ở xa; khác mật độ/số tia, nhiễu và rung xe cũng khiến ngưỡng nhỏ tách đất kém, tăng FP. Cần tách đất theo vùng theo ý tưởng Patchwork++, eps theo khoảng cách, rồi kiểm lại trên **ít nhất 20 khung thật**, chia tuning/held-out riêng. Đây là đề xuất kiểm chứng, chưa có số đo KITTI/VinFast trong báo cáo này.

## Bonus (nếu làm)

**A. Mô hình HF trên ảnh render và TUM; chạy CPU.**

Bảng 1 — Depth-Anything-V2-Small relative so với predictor `relative` giả lập, cùng ảnh render:

| Căn chỉnh | HF AbsRel | HF RMSE (m) | HF δ1 | Giả lập AbsRel | Giả lập RMSE (m) | Giả lập δ1 |
|---|---|---|---|---|---|---|
| none | 1.0694 | 13.0733 | 0.0416 | 0.7454 | 4.4176 | 0.0000 |
| median | 2.3099 | 34.4841 | 0.2754 | 0.1222 | 0.8510 | 0.9434 |
| lsq_depth | 0.7322 | 2.7266 | 0.2227 | 0.0786 | 0.3516 | 0.9241 |
| lsq_disparity | 0.0661 | 0.4379 | 0.9979 | 0.0397 | 0.2804 | 1.0000 |

Nguồn: `results/depth_hf.json → predictors.hf:depth-anything/Depth-Anything-V2-Small-hf.rows`; giả lập từ `results.json → depth.predictors.relative.rows`.

Bảng 2 — Depth-Anything-V2-Metric-Indoor-Small:

| Căn chỉnh | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2489 | 1.0621 | 0.4346 | 1.0000 |
| median | 0.1267 | 1.1110 | 0.7056 | 0.7532 |
| lsq_depth | 0.1394 | 0.6602 | 0.8833 | 1.0012 |
| lsq_disparity | 0.1625 | 1.2787 | 0.6777 | 1.0978 |

Nguồn: `results/depth_hf_metric.json → predictors.hf:depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf.rows`.

HF relative chỉ có quy ước affine disparity: `lsq_disparity` tốt rõ rệt; median và `lsq_depth` sai nặng vì căn sai dạng hàm. **Metric đã xuất mét: hàng `none` là số dùng được khi không có GT**; median giảm AbsRel nhưng scale 0.7532 khác 1, cho thấy lệch thang đo, và RMSE median còn tăng so với none. Sai cấu trúc vẫn tồn tại. Fit disparity cho metric không có lợi ở đây: AbsRel 0.1625, RMSE 1.2787 m đều kém median; cần chọn không gian căn phù hợp quy ước đầu ra, không mặc định fit disparity luôn tốt.

Mô hình thật kém predictor giả lập sau căn phù hợp vì giả lập được tạo trực tiếp từ GT với nhiễu đơn giản; ảnh render màu phẳng, thiếu kết cấu và ánh sáng thật là dữ liệu ngoài phân bố huấn luyện. Theo lưu ý Bước 6 trong README nhánh, đây không phải đánh giá công bằng cho mô hình, không thể suy rộng thành xếp hạng ngoài đời.

Bảng 3 — TUM: căn HF bằng đúng các điểm thưa, so với nội suy; chấm trên pixel hợp lệ không làm đầu vào:

| % điểm đầu vào | Phương pháp | AbsRel | RMSE (m) | xyz_p95 (m) |
|---|---|---|---|---|
| 1 | hf_sparse_aligned | 0.0399 | 0.1328 | 0.2806 |
| 1 | nearest | 0.0281 | 0.1453 | 0.1414 |
| 1 | linear | 0.0302 | 0.1268 | 0.2621 |
| 5 | hf_sparse_aligned | 0.0399 | 0.1336 | 0.2826 |
| 5 | nearest | 0.0126 | 0.0922 | 0.0539 |
| 5 | linear | 0.0146 | 0.0811 | 0.1179 |
| 10 | hf_sparse_aligned | 0.0399 | 0.1346 | 0.2868 |
| 10 | nearest | 0.0088 | 0.0718 | 0.0329 |
| 10 | linear | 0.0102 | 0.0639 | 0.0718 |

Nguồn: `results/tum_hf.json → table`, đối chiếu `results/tum_hf.csv` (nearest/linear cũng khớp `results/tum.csv`).

HF sparse aligned gần như không đổi theo mật độ: chỉ hai tham số cần fit, 1% đã đủ điểm, nên lỗi cấu trúc mô hình chi phối. Nội suy cải thiện rõ khi tăng điểm. Ở 1%, HF có RMSE 0.1328 m, thấp hơn nearest 0.1453 m nhưng cao hơn linear 0.1268 m; p95 HF 0.2806 m lại lớn hơn cả hai. Ở 5% và 10%, cả nearest/linear đều thắng HF về RMSE và p95. Vì thế căn ít điểm không sửa được lỗi hình học của mô hình; với robot phải xem đuôi lỗi và phân bố điểm, không chỉ khả năng fit scale/shift.

Ba lệnh chạy bonus trong `src/robot` (ghi lại để tái lập, không chạy lại khi soạn báo cáo):

```bash
python run_all.py depth --predictor hf --out results/depth_hf.json
python run_all.py depth --predictor hf --metric --model depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf --out results/depth_hf_metric.json
python run_all.py tum --predictor hf
```

Mô hình chạy CPU theo `perc3d/predict.py → huggingface`, pipeline dùng `device=-1`.

## Dùng AI

Tôi dùng Claude (Opus) để lập kế hoạch, review code và đối chiếu số; dùng Codex (gpt-6.1-sol) viết code 9 TODO và bản nháp báo cáo. Tôi đã đọc lại từng hàm, chạy test (17/17 PASS), chạy `run_all.py all`, đối chiếu mọi số trong báo cáo với file kết quả bằng script, và chạy `verify.py --rerun` (mọi mục PASS) trước khi nộp. Tiêu chí chọn cấu hình LiDAR (an toàn vật thấp, chỉ dùng seed 0–4) do tôi quyết định.
