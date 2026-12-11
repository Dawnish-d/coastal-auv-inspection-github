# GitHub上传说明

上传此目录的内容，使README.md、src/、scripts/位于仓库根目录。ZIP是交付压缩包，应先解压再提交；不要将整个ZIP作为唯一源码文件上传。没有创建远端仓库或执行push。

推荐先在GitHub新建空仓库，再在本机终端进入解压后的目录运行：

```bash
git init -b main
git add .
git diff --cached --stat
git commit -m "Initial coastal AUV simulation project"
git remote add origin https://github.com/YOUR_NAME/YOUR_REPOSITORY.git
git push -u origin main
```

将YOUR_NAME/YOUR_REPOSITORY替换为自己的仓库地址，GitHub身份验证由本人完成。目录中的.gitattributes保证脚本使用LF换行；README使用bash/python3调用，避免Windows共享目录丢失可执行权限影响运行。

未加入：build/、install/、log/、results/、Python缓存、虚拟环境、历史工程压缩包及整套报告素材。它们仍在原工程或共享经验库；需要发布实验数据时，可另作GitHub Release附件。少量效果图和JSON摘要放在docs/，可以随源码提交。

共享目录适合传递文件。运行仿真时建议将仓库克隆/复制到Ubuntu本地目录，之后重新colcon构建，不复用旧install/。

完整报告补充素材位于共享经验库 `机器人项目经验库/近岸AUV项目/报告补充素材`。
