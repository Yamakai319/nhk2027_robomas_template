# NHK2026_mcu_templateからの変更点

ほとんどNHK2026と同様

外部ピンPF0 PF1を立ち上げて、クロックをHSIからHSEにしている。

gitignoreを大幅に追加した。



## 🔧 `Core/Src/main.c` の変更点（NHK2026版からの改修内容と意図）

NHK2026版テンプレートをベースに、CAN FD通信の安全性・リアルタイム性の向上およびバグ防止のため、`Core/Src/main.c` の `USER CODE` 領域に以下の変更を加えています。NHK2026のコードを移植する際は、特に **`CAN_SEND()` と型変換関数の引数仕様変更** に注意してください。

### 1. DLC ⇔ ペイロードバイト数の相互変換関数の追加
* **変更箇所**: `fdcan_dlc_to_bytes()`、`bytes_to_fdcan_dlc()` を新設し、受信コールバック内の長い `switch` 文を関数呼び出しに置換。
* **意図**:
  * CAN FDでは8バイトを超える領域（12, 16, 20, 24, 32, 48, 64バイト）でバイト数とDLCマクロ値（`FDCAN_DLC_BYTES_*`）が一致しないため、送受信で共通の変換関数を用意して記述ミスを防ぐため。
  * CAN FDの規格に存在しないバイト数（例: `9` や `65` など）が渡された際に `HAL_ERROR` を返し、不正なDLC設定や送信バッファの範囲外読み出しを防止するため。

### 2. `CAN_SEND()` の引数変更（バイト数指定化）・スレッドセーフ化・エラー監視
* **変更箇所**:
  * シグネチャを `CAN_SEND(uint32_t CANID, uint32_t byte_len, const uint8_t *txdata, FDCAN_HandleTypeDef *hfdcan, const FDCAN_TxHeaderTypeDef *htxheader)` に変更（第2引数をDLCマクロ指定の `DataLength` からバイト数指定の `byte_len` に変更）。
  * グローバル変数 `TxHeader` を直接書き換えず、関数内でローカルコピー（`local_txheader`）を作成して送信するよう変更。
  * `NULL` ポインタチェック、0バイトフレーム送信時の安全なダミーポインタ渡しを追加。
  * 送信キュー追加失敗（`HAL_FDCAN_AddMessageToTxFifoQ` エラー）時の `printf` 出力を廃止し、エラーカウンタ `can_tx_error_count` のインクリメントに変更。
* **意図**:
  * **ヒューマンエラー防止**: 呼び出し側で直感的にバイト数（`8U`、`16U` など）を指定できるようにし、生のバイト数を誤ってDLCとして渡してしまうバグをなくすため。
  * **データ競合（Race Condition）の防止**: `main` ループと1kHzタイマ割り込み（`TIM6` 等）の双方から `CAN_SEND()` が呼ばれた際、共有の `TxHeader` が上書きされて別IDや別データ長で誤送信される問題を防ぐため。
  * **割り込み内のデッドロック・周期破綻防止**: 高周期の割り込み内から呼ばれる送信処理において、TX FIFO満杯時などにブロッキング通信である `printf`（`HAL_UART_Transmit`）が実行されると制御周期の破綻やSysTick優先度絡みのデッドロックを招くため、デバッガ等で安全に監視できるカウンタ変数へ置き換えた。

### 3. FDCAN受信コールバック `HAL_FDCAN_RxFifo1Callback()` の堅牢化
* **変更箇所**:
  * `hfdcan->Instance == FDCAN1` の判定を追加し、ハードコードされていた `&hfdcan1` を引数の `hfdcan` に変更。
  * 1回のコールバックで1フレームのみ読み出していた処理を、`while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) > 0U)` でFIFO内の全フレームを読み出すループに変更。
  * 配列・構造体の初期化を標準C準拠の `= {0}` に変更し、エラー時の `can_rx_error_count` 加算を追加。
  * `RxHeader.RxFrameType` によるリモートフレーム（`FDCAN_REMOTE_FRAME`）とデータフレーム（`FDCAN_DATA_FRAME`）の分岐を追加。
* **意図**:
  * バス負荷が高い状況で複数フレームが連続着信した際、RX FIFO1へのフレーム滞留や取りこぼしを防ぐため。
  * 将来FDCAN2/3を追加した際のインスタンス取り違えを防ぐため。
  * グローバルフィルタ設定（`FDCAN_FILTER_REMOTE`）で通過させたリモートフレーム（ペイロード空）を、通常のデータフレームと誤ってデコードしないようにするため。

### 4. 型変換関数群（`u8` ⇔ `float` / `int32_t`）の引数単位統一と未定義動作の解消
* **変更箇所**:
  * `u8_to_float()` と `u8_to_int()` の第3引数を「バイト数（`uint8_len`）」から **「要素数（`float_len` / `int_len`）」** に変更（ビッグエンディアン形式は維持）。
  * シフト演算時の `(uint32_t)` キャストを追加し、`union` による型変換を `<string.h>` の `memcpy` に置換。
  * 入力配列への `const` 修飾子付与、`NULL` チェック、ループ変数の符号なし整数（`uint32_t`）化を実施。
* **意図**:
  * **バッファオーバーフロー防止**: NHK2026版では `u8_to_*` がバイト数、`*_to_u8` が要素数と非対称だったため、誤って `float_to_u8` 等にバイト数を渡して配列外書き込み（スタック破壊）を起こす事故を防ぐため、4関数すべてを「要素数」に統一した。
  * **C/C++規格上の未定義動作（UB）の解消**: `uint8_t` が符号付き `int` に整数昇格したまま `<< 24` されると負数値（最上位ビット1）で未定義動作となる問題を解消するため。また、将来C++コードと共有した際に未定義動作となる `union` のType Punningを、C/C++両対応かつ最適化で単一命令になる `memcpy` に置き換えた。

### 5. FDCANフィルタ設定修正・TIM6開始時の初期割り込み防止
* **変更箇所**:
  * `interboard_comms_CAN_RxTxSettings_init()` 内の `HAL_FDCAN_ConfigGlobalFilter()` 第3引数を `FDCAN_FILTER_REJECT` から正しい `FDCAN_REJECT` に修正し、フィルタ設定構造体 `FDCAN_Filter_settings` を `= {0}` で初期化。
  * `interboard_comms_CAN_filter_init()` に、実機運用時は受信ID範囲（初期値はテスト用に `0x000〜0x7FF` 全通過）を絞る旨のコメントを追加。
  * `main()` にて `HAL_TIM_Base_Start_IT(&htim6)` の直前に `__HAL_TIM_CLEAR_IT(&htim6, TIM_IT_UPDATE)` を追加し、開始関数の戻り値判定を追加。
* **意図**:
  * HALのパラメータ仕様に合致した正しいマクロを指定し、`USE_FULL_ASSERT` 有効時のアサート停止や未初期化メンバによる不定動作を防ぐため。
  * `HAL_TIM_Base_Init()` 実行時にハードウェア仕様で立つ更新割り込みフラグ（`UIF`）を事前にクリアすることで、タイマ割り込み有効化と同時に意図しない初回割り込みが即座に発火するのを防ぐため。

---


## 📂 Git管理・除外ポリシー (`.gitignore`)

当プロジェクトは、STM32CubeMXで生成したコードをベースに、**CMake + VS Code** 環境で開発を行うための設定ファイル管理ルールを適用しています。
ローカル環境への依存を無くし、クリーンなリポジトリを保つため、以下のファイル群はGitの管理から除外しています。

### 1. STM32CubeMX & 各種IDE
* **除外対象**: `.mxproject`、`*.ioc.bak`、MDK-ARM (Keil) や STM32CubeIDE 固有のプロジェクトファイル（`.settings/`、`.project` など）
* **理由**: 開発環境をVS Code + CMakeに統一しているため、他のIDE用ファイルやCubeMXのバックアップファイルは共有しません。ピン割り当てやクロック設定などのハードウェア構成の「正」として、`.ioc` ファイル本体のみをバージョン管理しています。

### 2. ビルド成果物 & CMake 中間ファイル
* **除外対象**: `build/`、`Debug/` などの出力ディレクトリ、コンパイル済みバイナリ (`*.elf`, `*.hex`, `*.o` など)、および CMakeの中間生成ファイル (`CMakeCache.txt`, `CMakeFiles/`)
* **理由**: ビルド成果物はソースコードからいつでも再生成可能であるため除外します。また、誤ってインソースビルド（ルートディレクトリでの `cmake` 実行）をしてしまった場合でも、生成された中間ファイルによってGit履歴が汚れないようフェイルセーフとして除外指定しています。
* **注記**: `compile_commands.json` は絶対パスを含みローカル環境に依存するため、ルートに配置した場合でも管理対象外としています。

### 3. VS Code 設定
* **管理（共有）対象**: `.vscode/` 以下の `settings.json`、`tasks.json`、`launch.json`、`extensions.json`
* **除外対象**: `c_cpp_properties.json` およびユーザー個人のローカルワークスペース設定
* **理由**: 本プロジェクトでは IntelliSense（コード補完）のパス解決を **CMake Tools 拡張機能に動的に委譲** しています。設定の競合を防ぐため、静的な絶対パスが記述される `c_cpp_properties.json` はリポジトリに含めません。共有すべきデバッグ設定と推奨拡張機能のみをホワイトリスト化（`!`）して管理しています。

### 4. OS 固有ファイル & 一時ファイル
* **除外対象**: `.DS_Store` (macOS)、`Thumbs.db` (Windows)、各種ログ (`*.log`)、一時ファイル (`*.tmp`)
* **理由**: 異なるOSを使用する開発者が混在する環境で、OS特有の隠しファイルやサムネイルキャッシュがコミットに混入するのを防ぎ

---
