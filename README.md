# ArduHeli Sling · 吊重估算与悬停消摆

ArduPilot Lua applet for estimating suspended payload mass and damping sling swing on a single-main-rotor helicopter. It uses collective command, measured rotor RPM, and the flight controller’s existing acceleration and velocity estimates. The payload carries no electronics.

这个 Lua 脚本面向使用 ArduCopter Heli 的单主旋翼直升机（`FRAME_CLASS=6`）。用空钩和已知砝码的悬停总距与实测转速标定估重。在已标定绳长的近悬停工况，遥控开关可以启停消摆。模式 2 为快速消摆，模式 3 会借助机身水平速度估计并在低档预热。吊物端无需加装设备。

- [飞控安装、已知重量标定和遥控开关](README_zh.md)
- [软件仿真、评分口径与速度延迟试验](simulation/README_zh.md)
- [SD 卡用单文件脚本](APM/scripts/heli_sling.lua)

![两轴模型中的单次阵风摆角对比](simulation/results/gust.png)

3 kg 吊重、2 m 绳长的单次阵风仿真中，模式 3 将摆角峰值从关闭时的 4.32° 降至 2.74°。挂载后旋翼响应变慢时，模式 2 比模式 3 更快稳定。验证使用桌面 Lua 与软件动力学模型，完整固件、H7 实板和实际吊载表现仍待验证。绳长通过 `HSL_LENGTH` 手动设定。

## 复现与打包

在仓库根目录运行以下命令。仿真需 Python 3.12 和依赖文件中的库。标定脚本可直接读取 CSV，读取 DataFlash `.BIN` 另需 `pymavlink`。

```sh
python -m pip install -r requirements-sim.txt
python tests/run_lua.py mass damp integration adaptive fast guarded
python tests/phase_test.py
python tests/audit_guarded_state.py
python simulation/run_sim.py --out simulation/rerun
python simulation/plot_gust.py --out simulation/rerun/gust.png
python tools/bundle.py --archive
```

根目录的三个 Lua 文件供开发。打包脚本将它们合并到 `APM/scripts/heli_sling.lua`，并在 `dist/` 生成飞控包与仿真包。提交改变了控制逻辑时，重新生成仿真结果再发布。

## 许可证

项目源码和附带的合成仿真资料采用 [MIT 许可证](LICENSE)。ArduPilot 固件由 [ArduPilot 项目](https://github.com/ArduPilot/ardupilot) 独立分发。
