# 首の Pitch の反応と摩擦の試験モード（計画）

設計書: `docs/superpowers/specs/2027-01-01-pitch-response-test-design.md`

- [ ] `src/pitch_test.cpp`: CAN1 と Pitch の DM3507 だけを使う試験アプリ。送信は 1 ms ごとの esp_timer、受信タスクで記録と保護、コンソールは main タスク
- [ ] `platformio.ini` に `pitch_test`、`src/CMakeLists.txt` にソース、`src/main.cpp` の条件に `GAMMA_PITCH_TEST`
- [ ] README: 「脚の摩擦の試験モード」の次に節を足す
- [ ] 4 つの環境を 1 つずつビルドする（`stamp_p4`、`st3215_test`、`leg_friction_test`、`pitch_test`）
- [ ] 台上の確認は、設計書の「確認」のとおり
