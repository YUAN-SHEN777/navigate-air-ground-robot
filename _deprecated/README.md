# _deprecated —— 已被 `../verify.py` 取代的脚本

这些脚本是 P5 转向标定期间为验证各个假设而写的，**结论已经全部并入
`../PX4地面驱动方案.md` 第 14 章**。保留在这里只作为实验过程存档，不建议再跑。

| 文件 | 原用途 | 结论 |
|---|---|---|
| `verify_boost.py` | A/B/C 对照：伴速开/关、倒车、满油门 | 伴速 20 % vs 20 %，**无效** |
| `verify_boost2.py` | 纵向速度 → 转向能力扫描 | **完全非单调**，同速差 10 倍 |
| `verify_boost3.py` | 重复性（双稳态分布） | `P(转\|静止)=0/161=0%`、`97.1%` |
| `verify_boost4.py` | `GD_YAW_GAIN` 扫描 | 1.5→5.0 只把 20 % 提到 40 % |
| `verify_dither.py` | 纵向抖动破锁 | 40 %，**无效** |
| `verify_pivot.py` | 转向时 `v_cmd` 归零 + 借动量 | 33 % / 17 %，**无效** |
| `smoke_test.py` | 冒烟测试 | 已并入 `verify.py smoke` |

## 现在该用什么

```bash
python3 ../verify.py smoke      # 冒烟
python3 ../verify.py repeat -n 10
python3 ../verify.py scan
python3 ../verify.py gain
python3 ../verify.py pivot
python3 ../verify.py steer      # S1~S6 标定
python3 ../verify.py reversible # 4 阶段位移
```

## 注意

这些文件互相 `import` 时用的是裸模块名（`from verify_boost import ...`），
**在本目录内直接运行会 ImportError**。需要运行时请把它们拷回上一级目录。
