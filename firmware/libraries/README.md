# libraries — 逐飞 CYT4BB7 开源库（外部依赖）

本目录只保留说明文件。**逐飞 CYT4BB7 开源库没有随本仓库分发**，原因如下：

- 库本身体积较大，且包含 `libraries/sdk`、`zf_driver`、`zf_device` 等第三方代码；
- 库以 GPL-3.0 发布，应使用官方仓库的最新版本，而不是复制一份可能过期的副本；
- 源码仓库只保留团队自己写的 `user/` 代码和 IAR 工程。

## 下载

官方仓库：[SeekFree / 逐飞科技CYT4BB7开源库](https://gitee.com/seekfree/CYT4BB7_Library)

可以点击 Gitee 页面的“克隆/下载 → 下载 ZIP”，也可以直接：

```bash
git clone https://gitee.com/seekfree/CYT4BB7_Library.git
```

## 放回工程

官方压缩包内通常有 `Seekfree_CYT4BB_Opensource_Library/libraries/` 目录。将其中内容复制到本目录：

```text
firmware/libraries/
├─ doc/
├─ sdk/
├─ zf_common/
├─ zf_components/
├─ zf_device/
└─ zf_driver/
```

IAR 工程按相对路径引用 `firmware/libraries/...`，因此目录位置必须是这个层级，不能改名。下载库的外层目录名可以不同，但最终放回后应形成上面的 `libraries/` 结构。

## 版本与许可

- 官方仓库的 `master` 在整理本项目时显示为 **V3.11.0**。本源码快照没有保留原始 `libraries/doc` 的版本文件，所以这里不锁定具体 commit；如果编译时出现接口差异，请以工程源码和 IAR 工程文件为准，选择兼容的官方版本。
- 库的许可证是 **GPL-3.0**。使用、修改和再分发时请遵守官方仓库中的 GPL 条款和版权声明。
- 本目录下的实际库文件被 [firmware/.gitignore](../.gitignore) 排除；不要把下载后的库直接提交到源码仓库。
