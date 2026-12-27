# Stoplane

**次の指令を出した後でも、衝突せず止まれるか。**

上位AI・遠隔操作・軌道計画器が送る関節目標を、制御周期ごとに検査するC++17とPythonのライブラリです。単腕の胴体干渉、両腕の接近、床や固定治具との干渉を扱います。

[![CI](https://github.com/sige0002/stoplane/actions/workflows/ci.yml/badge.svg)](https://github.com/sige0002/stoplane/actions/workflows/ci.yml)
[English](README.md) · [デモとソースをダウンロード（ZIP）](https://github.com/sige0002/stoplane/archive/refs/heads/main.zip) · [動作原理](docs/contract.md) · [検証結果](docs/verification.md)

[![OpenArm V2が異なる二つの目標へ向かう途中で両手が接近する例](docs/preview.gif)](https://github.com/sige0002/stoplane/archive/refs/heads/main.zip)

出発姿勢と二つの目標姿勢はどちらも干渉しません。ところが、途中で指が交差します。公式の衝突メッシュを別のライブラリで照合したところ、このシミュレーションでは関節制限だけの場合に241フレーム中20フレームで接触があり、Stoplaneを通した場合は0でした。グラフは余裕を持たせたカプセル形状同士のすき間です。[検証方法](docs/openarm.md)

[ZIP](https://github.com/sige0002/stoplane/archive/refs/heads/main.zip) を展開し、`docs/replay.html` をブラウザで開くと操作できます。片腕と支柱が干渉する例、左右が独立して作業する例、推論結果が届かなくなる例も収録しています。通信や実機は不要です。

## 試す

Python 3.10以降とC++17コンパイラを使います。[uv](https://docs.astral.sh/uv/) があれば、次の1行でGitHubから直接デモを実行できます。

```sh
uvx --from git+https://github.com/sige0002/stoplane.git stoplane demo --out replay.html
```

ライブラリを使う場合は、リポジトリのルートで仮想環境を有効にして実行します。

```sh
python -m pip install .
stoplane demo --out replay.html --csv-dir traces
stoplane audit traces/cross-guard.csv
```

`stoplane audit traces/cross-baseline.csv` では、干渉が見つかった区間と部位を確認できます。終了コードは通過時0、軌道の拒否時1、入力エラー時2です。

## 自分のURDFを使う

```sh
stoplane import examples/slides.urdf --acceleration 1 --out slides.json
stoplane inspect --model slides.json
stoplane audit --model slides.json examples/slides.csv
```

最後の例は両端が正常でも途中で胴体と干渉するため、終了コード1になります。CSVの列名は関節名です。秒単位の `time` 列か `--dt` があれば区間速度も検査します。行と行の間は関節座標で直線補間します。

[URDFの説明](docs/urdf.md)に従ってローカルのSTL・OBJやプリミティブから形状を作れます。隣接リンクの除外、手先工具の外形、動作限界、関節の順序を事前に確認してください。

## 上位AIからの目標を検査する

```python
from stoplane import Guard, openarm

robot = openarm()
guard = Guard(robot, dt=0.01, margin=0.01, coast=0.02)
q, v = robot.home, [0.0] * 14
goal = list(q)
goal[2] = 0.45
cmd = guard.step(q, v, goal, now=1.0, state_time=1.0, action_time=0.96)
if not cmd.valid:
    raise RuntimeError(cmd.cause)
print(cmd.mode, cmd.q, cmd.stop, cmd.stop_time)
```

各周期で同一の `Guard` に最新の計測状態と推論元の観測時刻を渡します。二次の制御バリア関数（CBF）で加速度を修正し、次の1周期、遅延中の等速移動、停止までの経路を検査します。計算上限に達して判断できない候補は拒否します。異常時のラッチ解除には、停止後に新たに計測した状態と明示的なリセットが必要です。故障判定時に有効な指令は返りません。

- [複数の候補を比較し、推論停止を再現する例](examples/policy.py)
- [C++の単軸例](examples/servo.cpp)
- [加速度・トルク制約の数値検証](docs/oracle.md)
- [関連研究と設計判断](docs/research.md)

256本の模擬軌道では、10 mmの余裕を守って2.4秒以内に到達したのは停止経路の検査だけで208本、CBF併用で234本でした。残る22本は未達です。局所的な修正では行き止まりを解消できない場合があります。

[目標別の比較](docs/verification.md#which-goals-changed)では、上の256本と乱数シードを変えた256本を合わせ、CBFの追加で48本が未達から達成に変わり、逆は0本でした。どちらも同じ初期姿勢から指令に誤差なく追従するシミュレーションです。次のコマンドで、各目標と両方式の成否を JSON の `paired.goals` に出力します。

```sh
python tools/benchmark.py --paired --count 256 --seed 7301 > paired-7301.json
python tools/benchmark.py --paired --count 256 --seed 7302 > paired-7302.json
```

## 停止位置が予測とずれる条件

[単軸の計算例](docs/verification.md#when-does-the-stop-prediction-change)では、工具の中心が450 mmに達すると支柱に接触します。どちらもモデルの前提を外した例です。インストール後にリポジトリのルートで `python tools/stop_limits.py` を実行すると再現できます。

- **加速度を瞬時に変えられない場合。** 位置270 mm、速度0.8 m/sから、Guardは等速の1周期と惰走を含めて374 mmで停止すると予測します。制動時のジャークを20 m/s³に制限すると、今すぐ制動すれば430 mmですが、同じ1周期と惰走を経ると454 mmまで進みます。
- **計測後も動いていた場合。** 19 ms前の位置357 mmを使って停止を要求すると、既定の計測期限20 ms以内なので計測値は受理され、予測停止位置は437 mmです。計測後も0.8 m/sで等速移動していれば、理想的に制動しても452.2 mmに達します。

計測後の移動量と実際の制動経路は別途検証が必要です。複数軸で減速の仕方が異なると、停止位置に加えて途中の経路も変わります。

## トルクが制限内でも停止できるか

[QDDstop](https://github.com/sige0002/qddstop) と連携する[計算例](examples/effort.py)では、瞬時の各軸トルクを制限内に収めても、合計の機械的な吸収電力は70.18 Wに達し、仮定した50 Wの上限を超えます。この指令を棄却し、元の状態からQDDstopが別に計算した制動軌道の351サンプルを直線補間して検査します。荷物自体の形状は含みません。

```sh
python -m pip install git+https://github.com/sige0002/qddstop.git
python examples/effort.py
```

観測から指令反映までの時間が変動する場合は、[JitterServo](https://github.com/sige0002/jitterservo) で遅延の連続発生がフィードバックに与える影響も検討できます。

**実機未検証の研究用ソフトウェアです。** 実機への送信機能はありません。想定の加速度を実現できることが前提です。電源断、接触力、制御プロセス自体の停止に対する保護は扱いません。独立した保護機能と設備ごとの検証が必要です。[ライセンス](LICENSE) · [出典](NOTICE)
