# 接回 Agent-RUA

基线为 [T432-ux/agent · f5d0557](https://github.com/T432-ux/agent/tree/f5d0557619467b5b6586622957e66931dcb246cb)。[补丁](agent-rua.patch)包含父项目服务端、页面入口、导航和两份真机页面资源。已在基线副本应用补丁，五个文件逐字节对照原工程通过。

以下从本仓库根目录执行，假设旁边是干净的基线副本 `../agent`。已有真机改动的工程无需重复应用。请先确认目标目录不含需要保留的同名文件。

```bash
patch="$PWD/integration/agent-rua.patch"
git -C ../agent apply --check "$patch"
git -C ../agent apply "$patch"
git archive HEAD yambox02 | tar -x -C ../agent
```

父项目继续使用其自身的 `Start-RUA.sh` 和仿真操作台。相机接入需要独立获取工位标定。不要用本仓库的离线样例替换活动标定。只使用独立版时无需应用补丁。
