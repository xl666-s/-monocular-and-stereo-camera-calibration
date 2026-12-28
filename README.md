# CameraWorkbench · 相机标定工作台

在 Windows 上用棋盘格采集图像、完成单目或双目标定，并用实时画面检验结果。工作台支持普通单目摄像头，双目采集适用于左右画面并排输出的 WN CAMERA TB2。

## 下载安装

在本仓库的 **Releases → v1.0.0 → Assets** 下载 `CameraWorkbench-1.0.0-Windows-x64-Setup.exe`。中文安装向导会创建开始菜单入口，并提供桌面快捷方式。安装包已包含 OpenCV 和 Visual C++ 运行库。

运行环境为 Windows 10/11 x64。使用 YuNet 人脸测距需要支持 AVX2 的处理器。

## 第一次标定

1. 选中摄像头和单目或双目模式，填写棋盘**内角点**列数、行数，以及打印后的实际格边长。例如，9 列 × 7 行方格对应 8 列 × 6 行内角点。「生成棋盘格」可打开配套的打印工具。[ChessboardPrint](https://github.com/xl666-s/ChessboardPrint)
2. 设置目标组数，点击「开始采集」并选择保存目录。根据摆放框移动或倾斜棋盘，稳定后在预览画面上单击鼠标左键。双目模式会同时保存左右图。
3. 点击「单目标定」或「双目标定」。也可以结束采集，再从标定入口选择已有数据集。双目标定至少需要 10 组在左右图中都能检测到完整角点的图像。
4. 每次标定都会新建结果目录。单目输出 `mono.yml`；双目输出 `stereo.yml`、逐组误差表 `pairs.csv` 和校正对照图 `rectified.png`。

## 检验标定结果

| 入口 | 参数文件 | 画面与读数 |
| --- | --- | --- |
| 单目 · 重投影检验 | `mono.yml` | 叠加实际角点与投影点，显示每帧 RMS 和最大误差，单位为像素。 |
| 双目 · 棋盘尺寸检验 | `stereo.yml` | 测量最外侧内角点的横向、纵向跨度，与可分别填写的实测参考值比较，单位为毫米。 |
| 双目 · 双目测距验证 | `stereo.yml` | 用 YuNet 匹配左右人脸特征，显示人脸到左相机光心的距离，单位为厘米。 |

请选择与当前相机和采集分辨率对应的标定文件。

## 从源码编译

安装 Visual Studio 2022 的「使用 C++ 的桌面开发」工作负载、v143 工具集、Windows SDK 和 OpenCV **5.1.0** Windows x64 开发包。OpenCV 的 `build` 目录下应有 `include`、`x64/vc16/lib/opencv_world510.lib` 和 `x64/vc16/bin/opencv_world510.dll`。

在仓库根目录打开 **Developer PowerShell for VS 2022**，将路径改为本机的 OpenCV 目录后运行：

```powershell
$env:OpenCVBuild = 'C:\opencv\build'
msbuild .\CameraWorkbench\CameraWorkbench.sln /p:Configuration=Release /p:Platform=x64
.\CameraWorkbench\bin\Release\CameraWorkbench.exe
```

使用 Visual Studio 图形界面时，先设置同名环境变量并重启 Visual Studio，打开 `CameraWorkbench/CameraWorkbench.sln`，选择 **Release | x64** 生成。YuNet 模型权重已随源码提供。

## 构建 Windows 安装包

安装 Inno Setup 6（本版使用 6.4.3），在仓库根目录运行：

```powershell
.\CameraWorkbench\installer\build.ps1 -OpenCVBuild 'C:\opencv\build' -Iscc 'C:\Program Files (x86)\Inno Setup 6\ISCC.exe'
```

脚本会生成 Release 版本、收集 x64 运行库，并将安装包写入 `CameraWorkbench/dist/`。

## 第三方组件

相机采集、标定和几何运算使用 OpenCV。人脸检测采用 YuNet 3.0 的 libfacedetection 实现，源码中保留了原始许可声明。安装程序使用 Inno Setup，简体中文语言文件保留了译者署名。[YuNet 许可](YuNet-3.0/YuNet-3.0/LICENSE) · [OpenCV 许可](https://opencv.org/license/)
