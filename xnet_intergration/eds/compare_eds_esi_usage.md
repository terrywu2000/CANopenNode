# EDS 与 ESI 对比工具

在此目录执行 `python3 compare_eds_esi.py`，默认读取同目录的
`Kinco_FD_20250417_V1.2.eds` 和 `Kinco_FD_RX.xml`，并覆盖
`Kinco_FD_EDS_ESI_OD_Comparison.csv`。也可指定文件：

```bash
python3 compare_eds_esi.py --eds input.eds --esi input.xml --output report.csv
python3 compare_eds_esi.py --help
python3 -m unittest discover -s xnet_intergration/eds -p 'test_compare_eds_esi.py'
```

最后一条测试命令从仓库根目录执行。程序只依赖 Python 3 标准库。

## 字段及对比规则

- EDS 的 `DefaultValue` 和 ESI 的 `DefaultData` / `DefaultValue` 是文件中的默认值，
  不代表实际设备当前运行值。ESI 的 `Value` 单独输出，不作为默认值比较。
- EDS 段名中 `sub` 后面的数字按十六进制读取（例如 `sub10` 为 16）；
  CSV 的 `Subindex` 列按十进制输出。
- 本 ESI 在对象 `Object/Info` 和 `Object/Info/SubItem/Info` 中分别提供
  75 和 450 个 `DefaultData`；未发现 `Value` 或 `DefaultValue` 字段。
  子项通过 `DataType/SubItem` 的名称和 `SubIdx` 关联，而不是依据位置。
  `SubIndex 000` 未在数据类型中声明时，以该明确名称推断 subindex 为 0、
  类型为 USINT，解析状态列会注明这一推断。
- `DefaultData` 是十六进制字节串：仅对已知整数类型按小端、有符号性和类型宽度解析，
  超出类型宽度的字节必须为零。原始值无法解析时保留原文并标明状态；
  例如 `0x3011:2` 的 `DefaultData` 是 `1`，字节串长度不合法，不作数值推断。
  文本 `DefaultValue` 仅在可解析为整数时参与比较。
- ESI `MinData` 和 `MaxData` 是边界而非默认值，单独保留原始文本；JSON 列记录
  `DefaultData`、`DefaultValue`、`Value`、`MinData`、`MaxData` 的原始值和 XML
  位置。存在多个不一致的同类默认值，或 `DefaultData` 与 `DefaultValue` 的
  数值不一致时，标记冲突，不判定默认值相同或不同。
- 按 index/subindex 对齐只表示地址相同，不保证 CANopen 和 EtherCAT 版本的对象
  含义、单位或运行值相同；比较前应核对名称、类型和驱动器文档。空值表示文件
  未提供或无法解析，不等于零。
