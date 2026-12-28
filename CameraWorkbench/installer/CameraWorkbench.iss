; Compile after building Release|x64. Supply the OpenCV build and x64 CRT directories using /D.
#define AppName "相机标定工作台"
#define AppVersion "1.0.0"
#define ReleaseDir "..\bin\Release"

[Setup]
AppId={{098C0250-9874-49D9-AAD3-C21A85C8A44F}
AppName={#AppName}
AppVersion={#AppVersion}
AppPublisher=CameraWorkbench
VersionInfoVersion={#AppVersion}.0
VersionInfoProductName={#AppName}
VersionInfoDescription={#AppName}安装程序
DefaultDirName={localappdata}\Programs\CameraWorkbench
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
DisableProgramGroupPage=yes
DisableWelcomePage=no
WizardStyle=modern
SetupIconFile=..\CameraWorkbench.ico
UninstallDisplayIcon={app}\CameraWorkbench.exe
UninstallDisplayName={#AppName}
OutputDir=..\dist
OutputBaseFilename=CameraWorkbench-{#AppVersion}-Windows-x64-Setup
Compression=lzma2
SolidCompression=yes

[Languages]
Name: "zhCN"; MessagesFile: "ChineseSimplified.isl"

[Tasks]
Name: "desktopicon"; Description: "创建桌面快捷方式"; GroupDescription: "快捷方式"

[Files]
Source: "{#ReleaseDir}\CameraWorkbench.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#ReleaseDir}\opencv_world510.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#CrtDir}\*.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#ReleaseDir}\YuNet-LICENSE.txt"; DestDir: "{app}\licenses"; Flags: ignoreversion
Source: "{#OpenCVBuild}\LICENSE"; DestDir: "{app}\licenses"; DestName: "OpenCV-LICENSE.txt"; Flags: ignoreversion
Source: "{#OpenCVBuild}\etc\licenses\*"; DestDir: "{app}\licenses\OpenCV"; Flags: ignoreversion recursesubdirs

[Icons]
Name: "{userprograms}\{#AppName}"; Filename: "{app}\CameraWorkbench.exe"; WorkingDir: "{app}"
Name: "{userdesktop}\{#AppName}"; Filename: "{app}\CameraWorkbench.exe"; WorkingDir: "{app}"; Tasks: desktopicon

[Run]
Filename: "{app}\CameraWorkbench.exe"; Description: "启动{#AppName}"; Flags: postinstall nowait skipifsilent
