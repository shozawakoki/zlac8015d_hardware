# 電流指令の模擬試験

[3パッケージの準備と検証手順](https://github.com/shozawakoki/path_ladrc/blob/experiment/path-ladrc-current-dry-run/CURRENT_DRY.md)

このブランチは既存の実機ドライバもビルドする。模擬試験では専用の path_current_dry.launch.py だけを使用する。実機用の既存launchはモータを有効化し得るため使用しない。

- PathDryController は車輪位置から姿勢を積分し、前方注視点LADRCで電流要求を作る。単位はA。左右をjoint名で識別する。
- PathDrySystem は模擬制限器と理想プラント。ハードウェア通信機能はない。模擬終了または異常で状態を凍結し、同一インスタンスの再始動を禁止する。
- 模擬停止では電流を0にし、以後の運動積分を止める。実機の制動、惰行、保持、プロセス強制終了時の保護はこの試験から判断できない。
- 従来の zlac8015d_system.cpp、既存制御モード、既存保護は変更していない。

単体試験はリポジトリ直下で実行できる。

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude tests/test_path_dry.cpp -o /tmp/test_path_dry
/tmp/test_path_dry
```

## 模擬制御の独立記録

path_ladrc の dry_monitor.py --capture から起動した場合に、専用の子プロセスへ PATH_DRY_CAPTURE_DIR を設定する。既存ディレクトリは上書きしない。実機プラグインには作用しない。

模擬システムの read() で、積分直後の Plant、ROS時刻、単調時刻を事前確保した配列にコピーする。容量は終了通知を含め4096行。完了または異常の通知を一度記録した後、別スレッドが cycles.partial を書き出し、完了時に cycles.csv に改名する。制御中のファイル出力はない。強制終了・容量超過・保存失敗で最終CSVが残らないときは照合不能とする。実時間保証は行わない。

単体検証は path_ladrc の verify_capture.py を使用する。C++側全周期ログと、メッセージ欠番を模したログを比較し、元ログの欠損も検出する。
