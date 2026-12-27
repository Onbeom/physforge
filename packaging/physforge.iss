; Inno Setup script for PhysForge (Windows x64 installer).
; Built by packaging/build_release.py; needs dist\PhysForge from PyInstaller first.
; The person installing chooses the folder (default: Program Files, or the user's
; own programs folder when installing only for themselves).

#ifndef AppVersion
  #define AppVersion "0.3.0"
#endif

[Setup]
AppId={{C597573A-871D-452B-A740-9BDB905DDEE9}
AppName=PhysForge
AppVersion={#AppVersion}
AppVerName=PhysForge {#AppVersion}
AppPublisher=PhysForge
AppComments=Simulation toolkit: CFD (2D/3D, laminar and k-omega SST), JSON/CSV export
DefaultDirName={autopf}\PhysForge
DefaultGroupName=PhysForge
DisableDirPage=no
DisableProgramGroupPage=no
AllowNoIcons=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
OutputDir=..\release
OutputBaseFilename=PhysForge-{#AppVersion}-setup-win64
SetupIconFile=physforge.ico
UninstallDisplayIcon={app}\PhysForge.exe
UninstallDisplayName=PhysForge {#AppVersion}
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
ShowLanguageDialog=auto
LanguageDetectionMethod=uilanguage
VersionInfoVersion={#AppVersion}
VersionInfoProductName=PhysForge

[Languages]
Name: "korean"; MessagesFile: "compiler:Languages\Korean.isl"
Name: "english"; MessagesFile: "compiler:Default.isl"

[CustomMessages]
korean.CliShortcut=PhysForge 명령줄 (엔진)
english.CliShortcut=PhysForge command line (engine)
korean.ExamplesShortcut=PhysForge 예제 조건 파일
english.ExamplesShortcut=PhysForge example cases
korean.DocsShortcut=PhysForge 문서
english.DocsShortcut=PhysForge documentation

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"

[Files]
Source: "..\dist\PhysForge\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{group}\PhysForge"; Filename: "{app}\PhysForge.exe"; WorkingDir: "{userdocs}"
Name: "{group}\{cm:CliShortcut}"; Filename: "{cmd}"; Parameters: "/k ""{app}\PhysForgeCLI.exe"" --help"; WorkingDir: "{userdocs}"; IconFilename: "{app}\PhysForgeCLI.exe"
Name: "{group}\{cm:ExamplesShortcut}"; Filename: "{app}\examples"
Name: "{group}\{cm:DocsShortcut}"; Filename: "{app}\docs"
Name: "{group}\{cm:UninstallProgram,PhysForge}"; Filename: "{uninstallexe}"
Name: "{autodesktop}\PhysForge"; Filename: "{app}\PhysForge.exe"; WorkingDir: "{userdocs}"; Tasks: desktopicon

[Run]
Filename: "{app}\PhysForge.exe"; Description: "{cm:LaunchProgram,PhysForge}"; WorkingDir: "{userdocs}"; Flags: nowait postinstall skipifsilent
