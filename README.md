# HEXUDON · Team Alpha

Bộ giải C++17 cho bài toán điều phối xe trên lưới lục giác tại PROCON 2026. Alpha lập tuyến ghé quán udon, hẹn xe tiếp xăng và ước lượng tác động của vị trí cuối ngày lên những ngày sau.

**[Chuyện tụi mình đi thi PROCON](docs/HANH_TRINH.md)** · [Từ Hexgen đến Alpha](docs/KY_THUAT.md)
Mở [docs/index.html](docs/index.html) trong trình duyệt sau khi tải kho về để xem album ngoại tuyến. Chọn một ảnh rồi dùng phím ← và → để xem tiếp.


## Chạy một trận mẫu

Trên Linux với GNU Make và g++ hỗ trợ C++17, chạy từ thư mục gốc của kho.

```sh
make demo
```

Lệnh này biên dịch rồi chạy ngoại tuyến trên [bản đồ 7 × 7](examples/demo.json) với hai xe tuần tra và một xe tiếp xăng. Không cần tài khoản, máy chủ hay tải thêm trọng số.

```text
RESULT brands 5 dailySum 14 servings 20 valid 1
```

Trong lần chạy trên, đội đã ăn đủ 5 loại trong cả trận, từng ngày đạt 5 + 4 + 5 loại, tổng cộng 20 phần. Cờ `valid 1` cho biết các ngày đều hợp lệ theo bộ mô phỏng đi kèm. Điểm có thể thay đổi theo máy và thời gian tìm kiếm. Chạy `make test` để kiểm tra bản mẫu cho kết quả hợp lệ và có điểm.

Để tăng thời gian tìm kiếm lên hai giây mỗi ngày, sau khi biên dịch hãy chạy

```sh
./build/solve match --config examples/demo.json --types 001 --threads 2 --daytime 2 --seed 7
```

Chuỗi `001` gán loại xe theo thứ tự trong `agents`. Số 0 là xe tuần tra, số 1 là xe tiếp xăng. Vị trí được đánh số từ 0 theo từng hàng. Trong `cells`, các số 0, 1, 2, 3 lần lượt chỉ đồng bằng, đường, núi và ao. Chỉ dùng tệp cấu hình đáng tin cậy, đúng định dạng.

## Đọc mã nguồn

| Tệp | Vai trò |
|---|---|
| [game.hpp](src/game.hpp) | Lưới, di chuyển, nhiên liệu, tồn kho và mô phỏng từng bước |
| [planner.hpp](src/planner.hpp) | Tính đường giữa các điểm ghé và đánh giá tuyến |
| [search.hpp](src/search.hpp) | Cải thiện tuyến bằng SA và ALNS |
| [mang_a.hpp](src/mang_a.hpp) và [trọng số](src/mang_a_w.hpp) | Ước lượng giá trị trạng thái cuối ngày |
| [endpol.hpp](src/endpol.hpp) | Thử tinh chỉnh sau tìm kiếm, mặc định tắt |
| [solve.cpp](src/solve.cpp) | Chọn xe, điều phối tìm kiếm và chạy trận |

## Phạm vi lưu trữ

Kho lưu bản Alpha ngày 15/12/2026 từ commit nội bộ `e197dfe`. Mặc định mạng A tham gia đánh giá trong ALNS. Chế độ `match` đếm xe trên đường sau khi di chuyển và kiểm tra xăng lúc xuất phát. Đây là bản mô phỏng một đội, không đo TC4 của máy chủ.

Báo cáo kỹ thuật bao gồm cả Hexgen trước đó và các thử nghiệm đến 26/12. Kho chỉ đóng gói mã chạy Alpha và ví dụ tổng hợp. Muốn tái lập các bảng đo lịch sử cần thêm bản đồ, phiên bản đối chứng và nhật ký gốc được lưu riêng.
