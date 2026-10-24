# 验证工具

回放分析、验收门禁与五个运行时冒烟脚本。全部从工作区根目录执行。

## 回放与验收

```bash
scripts/verification/verify_replay.sh <bag> --backend super_lio
scripts/verification/verify_acceptance.sh <bag> \
  --expect-dynamic --backend super_lio --max-command-speed 2.4
```

报告含：backend 标签、里程计接收间隔 timing、里程计 (frame→child) 对、
命令安全统计（非有限数/峰值/跳变）。坏 bag/坏报告干净拒绝（exit 2）。

## 可视化报告

回放分析给数字，想看图（轨迹、速度、定位状态带、重定位事件）用可视化层：
`scripts/nav_record.sh` 录 bag，`python3 scripts/nav_report.py <bag> --map ...` 生成单文件 HTML。
详见 `docs/deployment/nav_visualization.md`。

## 运行时门禁（提交前一键全跑）

```bash
python3 scripts/smoke_super_lio_backend.py    # Super-LIO 归一契约
python3 scripts/smoke_small_point_lio.py      # Small Point LIO 归一契约
python3 scripts/smoke_lio_selector.py         # 后端互斥选择器
python3 scripts/smoke_modes.py                # 六模式图
python3 scripts/smoke_relocalization.py       # 冷启动两值(none/small_gicp) + QoS
```

## 静态契约

```bash
python3 scripts/runtime_contract_validation.py
python3 scripts/validate_mcu_protocol.py --check-doc
python3 scripts/validate_lio_imports.py --live
python3 scripts/validate_small_point_lio_imports.py --live
python3 scripts/validate_relocalization_imports.py --live
python3 scripts/audit_plan_evidence.py
```

详见 `STARTUP.md` 第 4 节。
