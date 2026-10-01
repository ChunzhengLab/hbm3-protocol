# HBM3 Protocol

基于 JEDEC 的 Rust HBM3 约束驱动协议模型。根目标是由操作行为、状态、资源和时间约束推导组合后果，同时保留标准允许的并行行为。

从这里继续：

1. [SPEC v0.3](docs/SPEC.md)：完整目标与验收要求。
2. [架构校准与当前任务](docs/ARCHITECTURE-CALIBRATION.md)：先完成 WRITE 纵向重构，再继续功能扩展。
3. [WRITE 共同事实与验收证据](docs/WRITE-CONTRACTS.md)：核心已修复 WRITE→RDA 过早 AP；独立 checker 仍有历史缺口，首轮架构 gate 尚未全部完成。[标准复核记录](docs/JEDEC-REVIEW.md#v03-约束语义复核) 保留原始观察。
4. [接续说明](HANDOFF.md)、[实现记录](docs/IMPLEMENTATION.md)、[运行指南与历史](docs/MODEL-GUIDE.md)。

## 目录

- `crates/`：核心、CLI、独立 checker，原有 crate 名和二进制名保留。
- `docs/`：规格、架构、复核、已有语义试点与回归案例。
- `ref/`：已校对的 HBM3、HBM4、IEEE 1500 转换文档、裁剪图、表格和查看页面。
- `profiles/`、`scenarios/`、`spec-data/`、`scripts/`：运行参数、输入、嵌入规则数据与验证工具。

## 运行

在本目录运行（Rust 1.94.1；本机 stable 对应该版本，offline 需要已缓存依赖）：

```sh
cargo +stable test --offline --workspace
cargo +stable clippy --offline --workspace --all-targets -- -D warnings
cargo +stable run --offline -p hbm3-cli -- run scenarios/basic-rw.jsonl --profile profiles/synthetic.json --until-fs 60000000 > /tmp/hbm3-basic.jsonl
cargo +stable run --offline -p hbm3-check -- protocol /tmp/hbm3-basic.jsonl --profile profiles/synthetic.json
```

当前仍使用 synthetic profile，完整 spec 与约束架构未验收。参考资料已人工校对，直接阅读 `ref/`，无需再次处理 PDF。
