# Từ một chiếc xe đứng yên đến bài toán của ngày mai

*Nhìn lại HEXUDON · 13/11 – 27/12/2026*

Có một con số mình muốn giữ lại sau mùa giải này. Trong một lần phát lại, ngày thứ bảy có 65 bước. Một xe tuần tra của mình đứng yên từ 54 đến 65 bước, tùy lần chạy. Mở đầu ngày hôm ấy, nó chỉ còn từ 0 đến 7 đơn vị xăng.

Nếu chỉ nhìn tuyến đường của ngày thứ bảy, mình sẽ cố tìm đường ngắn hơn. Nhưng quyết định khiến chiếc xe đứng yên đã được đưa ra từ tối hôm trước.

Hơn một tháng sau, khi biết kỳ NAPROCK tiếp theo sẽ đổi đề, mình quay lại ca này. Nó giúp mình kể trọn hành trình từ lúc viết chương trình đi ăn mì đến lúc huấn luyện một mạng nơ-ron để ước lượng những gì đội xe còn làm được trong hai ngày tới.

## Tháng 11 · Học cách đọc một trận đấu

Trong HEXUDON, mình điều khiển xe tuần tra và xe tiếp xăng trên lưới lục giác. Xe tuần tra ghé quán ăn udon. Muốn nạp đầy bình, hai xe phải gặp nhau trên cùng một ô. Một đoạn đường nhanh hôm nay có thể đông lên vào ngày mai vì lưu lượng của các đội trong hai ngày trước.

Bảng xếp hạng buộc mình phải nghĩ theo thứ tự. Trước hết là số loại mì khác nhau trong cả trận (TC1). Nếu bằng nhau, mới xét tổng số loại của từng ngày (TC2), rồi tổng số phần ăn (TC3), cuối cùng là thời gian phản hồi tích lũy (TC4), càng thấp càng tốt. Một đội ăn đủ năm loại trong cả ba ngày có TC1 bằng 5 và TC2 bằng 15. Ăn thêm mười phần cùng loại vẫn không bù được một loại còn thiếu ở TC1.

Vì thế mình cần nhìn thấy từng bước xe đi, từng lần nhận xăng và từng quán đã ghé. Mình xây bộ mô phỏng, công cụ phát lại và môi trường đấu chung đường. Khi một xe đi vào ao, cả kế hoạch trong lần nộp đó bị từ chối. Nếu đến hạn vẫn chưa có bài hợp lệ, cả đội phải đứng chờ. Trong chế độ giải từng ngày, Alpha ghi sẵn phương án chờ rồi thay bằng các phương án tốt hơn đã qua kiểm tra. Từ đây, thời điểm tìm ra bài hợp lệ đầu tiên cũng là một chỉ số cần đo.

### 17/11 · Phạt cạn xăng vào lúc nào?

Với Hexgen, mình thử tăng giá trị của xăng còn dư cuối ngày. Phạt cạn xăng mọi ngày làm mất 3,5% số phần ăn trên bộ 17 bản đồ. Xe bắt đầu tiết kiệm cả khi còn nhiều thời gian để đi tiếp và nạp lại.

Mình thu hẹp điều kiện. Chỉ áp dụng mức phạt trước một ngày ngắn, khi một bình đầy đủ dùng cho hôm sau. Trên ca phát lại mở đầu, qua sáu hạt giống ngẫu nhiên, TC2 trung bình đi từ **301,7 lên 306,7**. Số lần kẹt vì xăng giảm từ 1,8 xuống 1,1 mỗi trận. Khi chạy thêm ba phương án song song, con số còn 0,4.

Đó là kết quả của một ca cụ thể. Điều mình giữ lại cho những lần sau là câu hỏi đã giúp sửa nó. Khi một chiếc xe hết đường đi, mình cần tua ngược bao xa để tìm được quyết định gây ra chuyện đó?

## Cuối tháng 11 đến VKU · Học cách điều phối cả đội

Có lần Alpha lấy được 31 loại, trong khi một phương án khác lấy được 32. Để thêm loại cuối cùng, mình phải vừa chuyển một quán sang tuyến khác, vừa thêm điểm hẹn tiếp xăng. Thử riêng từng thay đổi rất dễ bỏ qua cặp thay đổi này.

Thiết kế M2 ngày 28/11 đặt điểm dừng của xe xăng vào trung tâm bài toán. Xe nào sẽ đến đó, vào bước nào, và chiếc xe còn lại có phải vòng quá xa để gặp nó? Trong Alpha, mình biểu diễn tuyến bằng các quán và điểm hẹn. Bộ lập kế hoạch tính đường giữa những điểm đó. Bộ mô phỏng kiểm tra lại lệnh của cả đội.

Hai cách tìm kiếm bổ sung cho nhau. **Luyện kim mô phỏng (SA)** cho phép tạm chấp nhận một tuyến kém hơn để tiếp tục thử các thay đổi nhỏ. **Tìm kiếm lân cận lớn thích nghi (ALNS)** gỡ một phần lời giải rồi dựng lại, tạo cơ hội thay đổi nhiều tuyến cùng lúc. Cuối cùng, mình chơi thử các ngày tiếp theo để chọn giữa những phương án còn lại.

Đầu tháng 12, M3 quay lại vấn đề ngày mai ở một dạng khác. Có loại mì ở xa hơn quãng đường cả ngày. Nếu chỉ thưởng khi xe đến quán, đi nửa đường hôm nay chẳng được gì. Mình thử thưởng cho việc tiến gần loại còn thiếu ở hai ngày cuối. Trong 12 trận được thiết kế cho tình huống này, cả 12 đều tăng một điểm TC1. Đó là cách kiểm tra xem ý tưởng có giải được đúng ca khó của nó hay không.

## Sau VKU · Cho máy học giá trị của một buổi tối

Từ 10/12, mình chuẩn bị cho NAPROCK với giả định sẽ tiếp tục thi HEXUDON. Trên các bản đồ mà nhiều đội đều đạt trần TC1, mỗi loại mì kiếm lại được vào ngày hôm sau trở nên quan trọng.

Mình kiểm tra lại cả những điều từng coi là hiển nhiên. Máy chủ luyện tập Nhật đếm xe trên đường sau khi di chuyển, trong khi bộ mô phỏng Việt Nam đếm trước. Mình đổi cách đếm dù mức tăng TC2 đo được còn chưa rõ. Riêng kiểm tra xăng, bộ lập kế hoạch vẫn kiểm từ lúc xuất phát, chặt hơn cách kiểm khi đến nơi của trọng tài Nhật.

Hai phương án cùng điểm hôm nay có thể để lại hai buổi sáng rất khác nhau. Mình lấy khoảng 44.000 trạng thái cuối ngày từ 1.000 trận tự chơi để huấn luyện **mạng A**. Dữ liệu đầu tiên có quá nhiều đội hình dùng nhiều xe xăng so với nhóm bản đồ Nhật đang xét. Trước khi đổi kiến trúc mạng, mình phải sửa cách lấy mẫu.

Điểm đặt mạng cũng quan trọng. Dùng mạng để chọn bài cuối cùng đem lại rất ít lợi ích vì bước đó đã chơi thử tương lai. Khi đưa dự đoán vào quyết định giữ hay bỏ một phương án ngay trong ALNS, mình thay đổi được những tuyến mà solver có cơ hội khám phá tiếp.

| Thử nghiệm trên 5 bản đồ Nhật | Cặp trận | Chênh lệch TC2 trung bình | Khoảng tin cậy 95% |
|---|---:|---:|---:|
| Lần đầu | 60 | +1,90 | +1,00 đến +2,90 |
| Xác nhận với hạt giống mới | 60 | +1,03 | +0,20 đến +1,90 |
| Gộp hai đợt | 120 | **+1,47** | **+0,84 đến +2,12** |

TC1 giữ nguyên. Không ghi nhận bài sai hoặc quá giờ trong phép đo này. Ngày 15/12, mình bật mạng A trong ALNS ở bản Alpha lưu trong kho. Mức tăng trên năm bản đồ vẫn cần được kiểm tra riêng nếu đổi bộ đề hoặc đối thủ.

## 16–26/12 · Học cách bác bỏ ý tưởng của mình

Một lần chạy hai bản giống hệt nhau cũng cho tỷ số 9 thắng, 47 hòa, 4 thua. Nếu đổi tên một bên thành “bản cải tiến”, mình rất dễ kể sai câu chuyện. Từ đó mình chú ý hơn đến độ dao động khi chạy lại, đổi hạt giống và xem kết quả theo từng bản đồ.

Có hai phép đo mình muốn nhớ. Trong 490 tình huống được chọn để chơi tiếp, ép lấy bài nhiều điểm nhất hôm nay chỉ thắng 109 lần và thua 371 lần. Trong một phép đo khác, kho ứng viên có bài đạt mốc tốt nhất đã quan sát ở 82 trên 100 lượt, nhưng chỉ 78 lượt thực sự nộp được bài đạt mốc. Một phép đo hỏi có nên hy sinh điểm trước mắt. Phép kia hỏi mình có nhận ra bài tốt khi nó đã ở trong tay hay chưa.

Ngày 26/12, mình có thêm hai kết quả đối đầu với cấu hình chuẩn K8. Hai đợt đều tắt mạng A và chỉ xét TC1 đến TC3 vì thiếu thời gian phản hồi chính thức.

| Thay đổi | Bản đồ × số hạt giống | Thắng / hòa / thua | Quyết định |
|---|---:|---:|---|
| Mix, sửa tuyến nhiều xe | 20 × 3 | 27 / 6 / 27 | Giữ K8 |
| S4.1, tìm quán gần có loại còn thiếu | 10 × 2 | 8 / 5 / 7 | Giữ K8 |

Mix có cả thắng lẫn thua trên 17 trong 20 bản đồ. S4.1 cộng dồn được thêm 22 điểm TC2 nhưng chỉ hơn một trận thắng. Mình chưa có đủ bằng chứng để đổi cấu hình. Hai bảng kết quả này cũng không thể dùng để suy ra sức mạnh của Alpha khi bật mạng A.

## 27/12 · Khép lại HEXUDON

Khi đề đổi, kế hoạch tám tuần dành cho SA và ALNS mất đi mục tiêu thi đấu ban đầu. Vẫn còn những câu hỏi mở, như cách phân bổ thời gian giữa tìm rộng và tìm sâu, hay liệu bản có mạng A đã thu hẹp được khoảng cách với đối thủ từng đánh bại bản cũ hay chưa. Mình để chúng ở trạng thái chưa có đáp án.

Nếu ngày mai nhận một đề hoàn toàn khác, ba việc đầu tiên mình sẽ làm là viết bộ kiểm tra độc lập, lưu một ca thất bại phát lại được và đo xem cùng một chương trình chạy hai lần có thể khác nhau bao nhiêu. Sau đó mới quyết định thuật toán nào đáng dành thời gian.

Chiếc xe đứng yên suốt 65 bước là lý do mình muốn lưu lại cả hành trình. Ở đầu mùa, mình đếm xem nó bỏ lỡ bao nhiêu quán. Đến cuối mùa, mình đã có cách lấy hai phương án từ tối hôm trước, cho chúng đi tiếp đến hết trận và kiểm tra xem quyết định nào thực sự tốt hơn.

---

*Ghi chú về số liệu.* Đây là tổng kết từ nhật ký dự án, không phải bảng xếp hạng giải. Các mốc đối chiếu gồm SOLVED mục S1, thiết kế M2 ngày 28/11, so sánh M3 ngày 06/12, tổng kết sau VKU ngày 24/12, báo cáo S14 và O04 ngày 26/12. Dữ liệu trận gốc được giữ riêng. [Bản chạy thử](../README.md) minh họa cách solver hoạt động trên một bản đồ tự tạo.
