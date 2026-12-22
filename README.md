# 重载无人机绳索吊运自动挂/脱钩系统（V3.0）

[![Online 3D Showcase](https://img.shields.io/badge/在线3D展示网站-GitHub%20Pages-1d4ed8?style=for-the-badge)](https://chen-dll.github.io/uav-auto-hook-system/)
[![SolidWorks 2024](https://img.shields.io/badge/SolidWorks%202024-0%20Clash%20V3-0f766e?style=for-the-badge)](./cad/05_Master_System_Assembly_v3.SLDASM)
[![MuJoCo 4.2](https://img.shields.io/badge/MuJoCo%204.2-5%2F5%20PASS%20(30~200kg)-16a34a?style=for-the-badge)](./sim/verification_metrics.json)

👉 **直接打开在线交互式 3D 展示网页（含全部 10 个零件 3D 预览、总装爆炸视图、SolidWorks 工程图与 MuJoCo 全流程动画）**：  
**https://chen-dll.github.io/uav-auto-hook-system/**

---

## 目录结构
- `index.html` & `web/` — 零外链静态展示网站（本地内置 Three.js、全部 10 个 SolidWorks V3 `.STL` 模型、工程渲染图与 32 秒全流程演示视频）
- `cad/` — SolidWorks 2024 原生参数化零件（`.SLDPRT`）、V3 零干涉总装配体（`05_Master_System_Assembly_v3.SLDASM`）及 `cad/exports/`（`.STEP` / `.STL` 发布包）
- `sim/` — MuJoCo 4.2.0 + MuJoCo Studio 全流程 10 阶段仿真代码、5 工况量化验证脚本（`verify_headless.py`）及全流程双视角渲染视频（`auto_hook_full_mission.mp4`）
- `docs/` — [V3 简明技术方案](./docs/V3_方案简述.md) 与 [详细技术设计及 200 kg 重载迁移报告](./docs/technical_design_and_migration_report.md)

## 本地运行 MuJoCo 验证
```powershell
python sim/verify_headless.py
python sim/render_rollout_video.py
```
