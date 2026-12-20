; Inno Setup script for KinetusLab (Rust edition; called "MuJoCo Lab" up to 0.9).
; Do not compile this directly: run installer\build_installer.ps1, which builds the app,
; stages the files in target\installer\stage and passes the version and paths below.

#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
#ifndef Stage
  #define Stage "..\target\installer\stage"
#endif
#ifndef OutDir
  #define OutDir "..\dist"
#endif
; the bundled Julia's version (build_installer.ps1 passes it; empty without Julia)
#ifndef JuliaVersion
  #define JuliaVersion ""
#endif
; the other parts' versions and the Julia environments' fingerprints (SHA-256 of their Manifest.toml):
; run over an install, the setup replaces only the parts that changed (the Parts page, [Code])
#ifndef EditorVersion
  #define EditorVersion AppVersion
#endif
#ifndef PkgVersion
  #define PkgVersion ""
#endif
#ifndef ExamplesHash
  #define ExamplesHash ""
#endif
#ifndef PlutoHash
  #define PlutoHash ""
#endif
; the update source for Help > Updates... (installer\update_source.txt)
#ifndef UpdateSource
  #define UpdateSource ""
#endif

; a test build (build_installer.ps1 -Test): its own AppId, name and folder, no file associations, so it
; installs beside a real KinetusLab without touching it
#ifdef TestBuild
  #define AppName "KinetusLab Test"
  #define AppGuid "{{9A41D0C7-3B62-4F18-A5E3-7C2D19B4E6F0}"
#else
  #define AppName "KinetusLab"
  #define AppGuid "{{6F3C2B8E-4A1D-4E7B-9C55-2D8A1F0B7E31}"
#endif
#define AppExe "kinetuslab.exe"
#define IdeExe "julia_editor.exe"

[Setup]
; the AppId of MuJoCo Lab, so KinetusLab is its upgrade (one entry in Installed apps)
AppId={#AppGuid}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher=Sudchai Boonto
AppComments=Teaching app for System Modelling and Analysis, built on the MuJoCo physics engine
DefaultDirName={autopf}\{#AppName}
DefaultGroupName={#AppName}
DisableProgramGroupPage=yes
; not the old "MuJoCo Lab" folder and Start-menu group: that install is removed first (see [Code])
UsePreviousAppDir=no
UsePreviousGroup=no
; "Install for me only" (no admin) by default; an admin may choose all users.
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
OutputDir={#OutDir}
#ifdef TestBuild
OutputBaseFilename=KinetusLab-Test-{#AppVersion}-Editor-{#EditorVersion}-Setup
#else
OutputBaseFilename=KinetusLab-{#AppVersion}-Setup
#endif
SetupIconFile={#Stage}\icon.ico
UninstallDisplayIcon={app}\icon.ico
UninstallDisplayName={#AppName}
#ifdef FastCompress
Compression=lzma2/fast
#else
Compression=lzma2/ultra64
#endif
SolidCompression=yes
WizardStyle=modern
CloseApplications=yes
; Explorer shows the .kinetus icon at once (see [Registry])
#ifndef TestBuild
ChangesAssociations=yes
#endif

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"
Name: "desktopide"; Description: "Create a desktop shortcut for Julia Editor (the Julia IDE)"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[InstallDelete]
; an update removes the previous Julia program and the package's own folders first, so no file of the
; old version stays mixed in with the new one (user, 2026-12-14). The depot (julia\depot) stays, so the
; compiled packages are reused and an update takes seconds, not 14 minutes; only when Julia's minor
; version changes (its old compiled files cannot be used) is depot\compiled removed too. The examples
; and pluto folders are left (a student may have saved a script there); models, settings and the
; user's own Julia files live in %APPDATA%\KinetusLab and are not touched.
; Only the parts this setup replaces (WantPart: 0 KinetusLab, 1 Julia Editor, 2 KinetusLab.jl, 3 Julia).
Type: filesandordirs; Name: "{app}\julia\bin"; Check: WantPart(3)
Type: filesandordirs; Name: "{app}\julia\lib"; Check: WantPart(3)
Type: filesandordirs; Name: "{app}\julia\libexec"; Check: WantPart(3)
Type: filesandordirs; Name: "{app}\julia\share"; Check: WantPart(3)
Type: filesandordirs; Name: "{app}\julia\include"; Check: WantPart(3)
Type: filesandordirs; Name: "{app}\julia\etc"; Check: WantPart(3)
Type: filesandordirs; Name: "{app}\julia\depot\compiled"; Check: JuliaMinorChanges
Type: filesandordirs; Name: "{app}\KinetusLab.jl\src"; Check: WantPart(2)
Type: filesandordirs; Name: "{app}\KinetusLab.jl\ext"; Check: WantPart(2)
Type: filesandordirs; Name: "{app}\KinetusLab.jl\compat"; Check: WantPart(2)
Type: filesandordirs; Name: "{app}\KinetusLab.jl\test"; Check: WantPart(2)
Type: filesandordirs; Name: "{app}\KinetusLab.jl\docs"; Check: WantPart(2)
Type: filesandordirs; Name: "{app}\KinetusLab.jl\models"; Check: WantPart(2)

[Files]
; four parts, each installed only when it is new here or changed (the Parts page, [Code]):
; 0 KinetusLab (the app, MuJoCo, the viewer, the runtime DLLs), 1 Julia Editor, 2 the KinetusLab.jl
; package (its code, examples and manual), 3 Julia with the packages' environments (examples and pluto
; Manifest.toml) and depot. versions.json is written by [Code] (each part's version as installed).
Source: "{#Stage}\*"; DestDir: "{app}"; Excludes: "\julia\*,\KinetusLab.jl\*,\julia_editor.exe,\julia_editor.ico,\versions.json"; Flags: ignoreversion recursesubdirs createallsubdirs; Check: WantPart(0)
Source: "{#Stage}\julia_editor.exe"; DestDir: "{app}"; Flags: ignoreversion; Check: WantPart(1)
Source: "{#Stage}\julia_editor.ico"; DestDir: "{app}"; Flags: ignoreversion; Check: WantPart(1)
Source: "{#Stage}\KinetusLab.jl\*"; DestDir: "{app}\KinetusLab.jl"; Excludes: "\pluto\*,\examples\Manifest.toml,\examples\Project.toml"; Flags: ignoreversion recursesubdirs createallsubdirs; Check: WantPart(2)
Source: "{#Stage}\julia\*"; DestDir: "{app}\julia"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist; Check: WantPart(3)
Source: "{#Stage}\KinetusLab.jl\pluto\*"; DestDir: "{app}\KinetusLab.jl\pluto"; Flags: ignoreversion recursesubdirs createallsubdirs skipifsourcedoesntexist; Check: WantPart(3)
Source: "{#Stage}\KinetusLab.jl\examples\Manifest.toml"; DestDir: "{app}\KinetusLab.jl\examples"; Flags: ignoreversion skipifsourcedoesntexist; Check: WantPart(3)
Source: "{#Stage}\KinetusLab.jl\examples\Project.toml"; DestDir: "{app}\KinetusLab.jl\examples"; Flags: ignoreversion skipifsourcedoesntexist; Check: WantPart(3)

[Icons]
Name: "{group}\{#AppName}"; Filename: "{app}\{#AppExe}"; IconFilename: "{app}\icon.ico"; WorkingDir: "{app}"
Name: "{group}\Julia Editor"; Filename: "{app}\{#IdeExe}"; IconFilename: "{app}\julia_editor.ico"; WorkingDir: "{app}"
Name: "{group}\MuJoCo simulate (viewer)"; Filename: "{app}\simulate.exe"; WorkingDir: "{app}"
Name: "{group}\{cm:UninstallProgram,{#AppName}}"; Filename: "{uninstallexe}"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\{#AppExe}"; IconFilename: "{app}\icon.ico"; WorkingDir: "{app}"; Tasks: desktopicon
Name: "{autodesktop}\Julia Editor"; Filename: "{app}\{#IdeExe}"; IconFilename: "{app}\julia_editor.ico"; WorkingDir: "{app}"; Tasks: desktopide

#ifndef TestBuild
[Registry]
; saved models (.kinetus) open in KinetusLab with a double-click, with its icon (HKA: this user, or all users)
Root: HKA; Subkey: "Software\Classes\.kinetus"; ValueType: string; ValueName: ""; ValueData: "KinetusLab.Model"; Flags: uninsdeletevalue uninsdeletekeyifempty
Root: HKA; Subkey: "Software\Classes\.kinetus\OpenWithProgids"; ValueType: string; ValueName: "KinetusLab.Model"; ValueData: ""; Flags: uninsdeletevalue uninsdeletekeyifempty
Root: HKA; Subkey: "Software\Classes\KinetusLab.Model"; ValueType: string; ValueName: ""; ValueData: "KinetusLab model"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\KinetusLab.Model\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\icon.ico"
Root: HKA; Subkey: "Software\Classes\KinetusLab.Model\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\{#AppExe}"" ""%1"""
#endif

[UninstallDelete]
; written by precompile_julia.cmd / Julia at run time
Type: filesandordirs; Name: "{app}\julia\depot\compiled"
Type: filesandordirs; Name: "{app}\julia\depot\logs"
Type: filesandordirs; Name: "{app}\julia\depot\scratchspaces"
; Pluto writes a sample notebook when the setup compiles it
Type: filesandordirs; Name: "{app}\julia\depot\pluto_notebooks"
Type: files; Name: "{app}\julia\precompile_done.txt"
; what an update moved aside (Help > Updates...: src/update.rs), if the program never started again
Type: files; Name: "{app}\*.old-update"
Type: filesandordirs; Name: "{app}\.update-new"
Type: filesandordirs; Name: "{app}\KinetusLab.jl\*.old-update"
Type: files; Name: "{app}\versions.json"

; Custom models are saved by the app per user in %APPDATA%\KinetusLab\user_models,
; so they survive updates and are kept on uninstall. The app moves 0.9's %APPDATA%\MuJoCo Lab there
; the first time it starts.

[Run]
; Julia (PID page, Julia IDE, Pluto) is compiled for this location after the files are installed, with
; its progress shown: see julia_progress.iss
; KinetusLab is the main program; Julia Editor (the Julia IDE) can open it and its windows too
Filename: "{app}\{#AppExe}"; Description: "{cm:LaunchProgram,{#AppName}}"; Flags: nowait postinstall skipifsilent
Filename: "{app}\{#IdeExe}"; Description: "Launch Julia Editor (the Julia IDE)"; Flags: nowait postinstall skipifsilent unchecked


[Code]
// --- the parts (0 KinetusLab, 1 Julia Editor, 2 KinetusLab.jl, 3 Julia): run over an install, the setup
// replaces only the parts that changed, chosen on the Parts page (user, 2026-12-20) ---
var
  Want: array[0..3] of Boolean;   // this setup installs the part
  Old: array[0..3] of String;     // the version installed here ('' none), Julia: its version
  JuliaSame: Boolean;             // the installed Julia and its package environments are this setup's
  Upgrade: Boolean;               // an install of KinetusLab with its parts' versions is here
  Decided: Boolean;
  PartsPage: TWizardPage;
  PartsList: TNewCheckListBox;

function WantPart(I: Integer): Boolean;
begin
  Result := Want[I];
end;

// MuJoCo Lab 0.9 (same AppId) installed in a "MuJoCo Lab" folder: uninstall it quietly before installing
// KinetusLab in its own folder (its uninstaller keeps %APPDATA%, so models and settings stay).
function OldInstall(var Uninst: String): Boolean;
var Key, Loc: String; Root: Integer;
begin
  Result := False;
#ifdef TestBuild
  Exit;
#endif
  Key := 'Software\Microsoft\Windows\CurrentVersion\Uninstall\{6F3C2B8E-4A1D-4E7B-9C55-2D8A1F0B7E31}_is1';
  if RegQueryStringValue(HKCU, Key, 'InstallLocation', Loc) then Root := HKCU
  else if RegQueryStringValue(HKLM, Key, 'InstallLocation', Loc) then Root := HKLM
  else Exit;
  if Pos('MuJoCo Lab', Loc) = 0 then Exit;     // already a KinetusLab folder: a normal update
  Result := RegQueryStringValue(Root, Key, 'UninstallString', Uninst);
  Uninst := RemoveQuotes(Uninst);
end;

// The Julia version already installed in the chosen folder: julia_version.txt (from 0.10.12 on), else
// the minor version from Julia's stdlib folder (share\julia\stdlib\v1.13); '' when none.
function InstalledJulia(App: String): String;
var S: AnsiString; F: TFindRec;
begin
  Result := '';
  if LoadStringFromFile(App + '\julia\julia_version.txt', S) then begin
    Result := Trim(String(S));
    Exit;
  end;
  if FindFirst(App + '\julia\share\julia\stdlib\v*', F) then begin
    try
      repeat
        if (F.Attributes and FILE_ATTRIBUTE_DIRECTORY) <> 0 then Result := Copy(F.Name, 2, 20);
      until not FindNext(F);
    finally
      FindClose(F);
    end;
  end;
end;

// '1.13.4' -> '1.13' (a minor version stays as it is)
function MinorOf(V: String): String;
var P, Q: Integer; Rest: String;
begin
  Result := V;
  P := Pos('.', V);
  if P = 0 then Exit;
  Rest := Copy(V, P + 1, Length(V));
  Q := Pos('.', Rest);
  if Q > 0 then Result := Copy(V, 1, P + Q - 1);
end;

// A note on the Ready page when the update changes Julia's minor version (1.13 -> 1.14): patch
// updates (1.13.4 -> 1.13.5) are bug fixes and need no note (user, 2026-12-14).
function JuliaNoteFor(Old, New, Space, NewLine: String): String;
begin
  Result := '';
  if (Old = '') or (New = '') or (MinorOf(Old) = MinorOf(New)) then Exit;
  Result := 'Julia update:' + NewLine +
    Space + 'This update moves the Julia inside KinetusLab from ' + Old + ' to ' + New + '.' + NewLine +
    Space + 'Your scripts normally run unchanged. Compiling the Julia packages takes' + NewLine +
    Space + 'longer this time (about 15 minutes). To stay on Julia ' + MinorOf(Old) + ', keep the setup file' + NewLine +
    Space + 'of the version you have now.';
end;

// InstallDelete: the update changes Julia's minor version (must run before the files are replaced,
// which it does: InstallDelete comes first)
function JuliaMinorChanges(): Boolean;
var Old: String;
begin
  Old := InstalledJulia(ExpandConstant('{app}'));
  Result := Want[3] and (Old <> '') and ('{#JuliaVersion}' <> '') and (MinorOf(Old) <> MinorOf('{#JuliaVersion}'));
end;

function JuliaNote(Space, NewLine: String): String;
begin
  Result := '';
  if Want[3] then
    Result := JuliaNoteFor(InstalledJulia(ExpandConstant('{app}')), '{#JuliaVersion}', Space, NewLine);
end;

// a string value in versions.json: "Julia Editor": "0.11.0" ('' when it is not there)
function JsonValue(S, Name: String): String;
var P: Integer;
begin
  Result := '';
  P := Pos('"' + Name + '"', S);
  if P = 0 then Exit;
  S := Copy(S, P + Length(Name) + 2, Length(S));
  P := Pos('"', S);
  if P = 0 then Exit;
  S := Copy(S, P + 1, Length(S));
  P := Pos('"', S);
  if P = 0 then Exit;
  Result := Copy(S, 1, P - 1);
end;

// KinetusLab.jl's version: version = "1.0.0-beta.1" in its Project.toml
function TomlVersion(F: String): String;
var L: TArrayOfString; I, P: Integer; T: String;
begin
  Result := '';
  if not LoadStringsFromFile(F, L) then Exit;
  for I := 0 to GetArrayLength(L) - 1 do begin
    T := Trim(L[I]);
    if Copy(T, 1, 7) = 'version' then begin
      P := Pos('"', T);
      T := Copy(T, P + 1, Length(T));
      Result := Copy(T, 1, Pos('"', T) - 1);
      Exit;
    end;
  end;
end;

// one piece of a version: up to the next . or -
function NextPiece(var S: String): String;
var I: Integer;
begin
  I := 1;
  while (I <= Length(S)) and (S[I] <> '.') and (S[I] <> '-') do I := I + 1;
  Result := Copy(S, 1, I - 1);
  S := Copy(S, I + 1, Length(S));
end;

// -1, 0, 1 as A is older than, the same as, newer than B (1.0.0-beta.2 > 1.0.0-beta.1, 1.0.0 > 1.0.0-beta.2)
function CompareVer(A, B: String): Integer;
var X, Y: String; NX, NY: Integer;
begin
  Result := 0;
  while (Result = 0) and ((A <> '') or (B <> '')) do begin
    X := NextPiece(A);
    Y := NextPiece(B);
    NX := StrToIntDef(X, -1);
    NY := StrToIntDef(Y, -1);
    if (NX >= 0) and (NY >= 0) then begin
      if NX < NY then Result := -1 else if NX > NY then Result := 1;
    end
    else if (X = '') and (Y <> '') then Result := 1          // a release is newer than its pre-release
    else if (Y = '') and (X <> '') then Result := -1
    else Result := CompareStr(X, Y);
    if Result < 0 then Result := -1 else if Result > 0 then Result := 1;
  end;
end;

function SameHash(F, H: String): Boolean;
begin
  Result := FileExists(F) and (H <> '') and (Lowercase(GetSHA256OfFile(F)) = Lowercase(H));
end;

// what is installed in the chosen folder, and which parts this setup replaces by default: all on a
// new install (or /PARTS=all); else a part that is missing or older here, and Julia when its version
// or a package environment (Manifest.toml) differs
procedure DecideParts;
var App, S, Mode: String; Txt: AnsiString; Nv: array[0..2] of String; I: Integer;
begin
  App := ExpandConstant('{app}');
  Nv[0] := '{#AppVersion}'; Nv[1] := '{#EditorVersion}'; Nv[2] := '{#PkgVersion}';
  Old[0] := ''; Old[1] := ''; Old[2] := ''; Old[3] := '';
  if LoadStringFromFile(App + '\versions.json', Txt) then begin
    S := String(Txt);
    Old[0] := JsonValue(S, 'KinetusLab');
    Old[1] := JsonValue(S, 'Julia Editor');
  end;
  if not FileExists(App + '\{#AppExe}') then Old[0] := '';
  if not FileExists(App + '\{#IdeExe}') then Old[1] := '';
  Old[2] := TomlVersion(App + '\KinetusLab.jl\Project.toml');
  if FileExists(App + '\julia\bin\julia.exe') then Old[3] := InstalledJulia(App);
  JuliaSame := (Old[3] <> '') and (Old[3] = '{#JuliaVersion}')
    and SameHash(App + '\KinetusLab.jl\examples\Manifest.toml', '{#ExamplesHash}')
    and SameHash(App + '\KinetusLab.jl\pluto\Manifest.toml', '{#PlutoHash}');
  Upgrade := (Old[0] <> '') and (Old[1] <> '');
  Mode := Lowercase(ExpandConstant('{param:PARTS|}'));
  for I := 0 to 2 do
    Want[I] := (not Upgrade) or (Mode = 'all') or (Old[I] = '') or (CompareVer(Nv[I], Old[I]) > 0);
  Want[3] := ('{#JuliaVersion}' <> '') and ((not Upgrade) or (Mode = 'all') or not JuliaSame);
  Decided := True;
  Log(Format('Parts: KinetusLab %s -> %s (%d), Julia Editor %s -> %s (%d), KinetusLab.jl %s -> %s (%d), Julia %s -> %s same=%d (%d)', [
     Old[0], Nv[0], Ord(Want[0]), Old[1], Nv[1], Ord(Want[1]), Old[2], Nv[2], Ord(Want[2]),
     Old[3], '{#JuliaVersion}', Ord(JuliaSame), Ord(Want[3])]));
end;

// "0.11.0 -> 0.11.1", "0.11.0 (up to date)", "0.11.2 (newer than this setup's 0.11.1)", "new"
function PartChange(OldV, NewV: String): String;
begin
  if OldV = '' then Result := 'new: ' + NewV
  else if CompareVer(NewV, OldV) > 0 then Result := OldV + '  ->  ' + NewV
  else if CompareVer(NewV, OldV) = 0 then Result := OldV + '  (up to date)'
  else Result := OldV + '  (newer than this setup''s ' + NewV + ')';
end;

function JuliaChange: String;
begin
  if Old[3] = '' then Result := 'new: ' + '{#JuliaVersion}'
  else if JuliaSame then Result := Old[3] + '  (up to date)'
  else if Old[3] <> '{#JuliaVersion}' then Result := Old[3] + '  ->  ' + '{#JuliaVersion}'
  else Result := Old[3] + ', packages changed';
end;

procedure InitializeWizard;
begin
  PartsPage := CreateCustomPage(wpSelectDir, 'Parts to update',
    'KinetusLab is already installed in this folder. Choose what this setup replaces.');
  PartsList := TNewCheckListBox.Create(PartsPage);
  PartsList.Parent := PartsPage.Surface;
  PartsList.Left := 0;
  PartsList.Top := 0;
  PartsList.Width := PartsPage.SurfaceWidth;
  PartsList.Height := PartsPage.SurfaceHeight;
end;

function ShouldSkipPage(PageID: Integer): Boolean;
begin
  Result := False;
  if (PartsPage <> nil) and (PageID = PartsPage.ID) then begin
    DecideParts;
    Result := not Upgrade;
  end;
end;

procedure CurPageChanged(CurPageID: Integer);
begin
  if (PartsPage = nil) or (CurPageID <> PartsPage.ID) then Exit;
  PartsList.Items.Clear;
  PartsList.AddGroup('Ticked: newer in this setup. Tick an up-to-date part to reinstall it (a repair).', '', 0, nil);
  PartsList.AddCheckBox('KinetusLab (the app, MuJoCo)', PartChange(Old[0], '{#AppVersion}'), 0, Want[0], True, False, False, nil);
  PartsList.AddCheckBox('Julia Editor', PartChange(Old[1], '{#EditorVersion}'), 0, Want[1], True, False, False, nil);
  PartsList.AddCheckBox('KinetusLab.jl (the Julia package, its manual)', PartChange(Old[2], '{#PkgVersion}'), 0, Want[2], True, False, False, nil);
  if '{#JuliaVersion}' <> '' then
    PartsList.AddCheckBox('Julia and its packages (compiled after installing)', JuliaChange, 0, Want[3], True, False, False, nil);
end;

function NextButtonClick(CurPageID: Integer): Boolean;
var I: Integer; Any: Boolean;
begin
  Result := True;
  if (PartsPage = nil) or (CurPageID <> PartsPage.ID) then Exit;
  Any := False;
  for I := 0 to 3 do begin
    if (I < 3) or ('{#JuliaVersion}' <> '') then Want[I] := PartsList.Checked[I + 1] else Want[I] := False;
    Any := Any or Want[I];
  end;
  // a silent setup with every part up to date finishes, replacing nothing
  if not Any and not WizardSilent then begin
    MsgBox('Nothing is ticked: every part is up to date. Tick a part to reinstall it, or press Cancel to leave KinetusLab as it is.',
           mbInformation, MB_OK);
    Result := False;
  end;
end;

// versions.json: each part's version as it is now (the parts not replaced keep theirs), and the update
// source (this setup's, else the one there was)
procedure WriteVersions;
var F, Src: String; Txt: AnsiString; L: TArrayOfString; V0, V1: String;
begin
  F := ExpandConstant('{app}\versions.json');
  Src := '{#UpdateSource}';
  if (Src = '') and LoadStringFromFile(F, Txt) then Src := JsonValue(String(Txt), 'update_source');
  if Want[0] then V0 := '{#AppVersion}' else V0 := Old[0];
  if Want[1] then V1 := '{#EditorVersion}' else V1 := Old[1];
  SetArrayLength(L, 1);
  L[0] := '{' + #13#10 + '  "parts": {' + #13#10 +
          '    "KinetusLab": "' + V0 + '",' + #13#10 +
          '    "Julia Editor": "' + V1 + '"' + #13#10 + '  }';
  if Src <> '' then begin
    StringChangeEx(Src, '\', '\\', True);
    L[0] := L[0] + ',' + #13#10 + '  "update_source": "' + Src + '"';
  end;
  L[0] := L[0] + #13#10 + '}';
  SaveStringsToUTF8FileWithoutBOM(F, L, False);
end;

procedure AddMemo(var Memo: String; Part, NewLine: String);
begin
  if Part = '' then Exit;
  if Memo <> '' then Memo := Memo + NewLine + NewLine;
  Memo := Memo + Part;
end;

function UpdateReadyMemo(Space, NewLine, MemoUserInfoInfo, MemoDirInfo, MemoTypeInfo,
  MemoComponentsInfo, MemoGroupInfo, MemoTasksInfo: String): String;
var S: String;
begin
  Result := '';
  AddMemo(Result, MemoUserInfoInfo, NewLine);
  AddMemo(Result, MemoDirInfo, NewLine);
  AddMemo(Result, MemoTypeInfo, NewLine);
  AddMemo(Result, MemoComponentsInfo, NewLine);
  AddMemo(Result, MemoGroupInfo, NewLine);
  AddMemo(Result, MemoTasksInfo, NewLine);
  if Upgrade then begin
    S := '';
    if Want[0] then S := S + Space + 'KinetusLab ' + PartChange(Old[0], '{#AppVersion}') + NewLine;
    if Want[1] then S := S + Space + 'Julia Editor ' + PartChange(Old[1], '{#EditorVersion}') + NewLine;
    if Want[2] then S := S + Space + 'KinetusLab.jl ' + PartChange(Old[2], '{#PkgVersion}') + NewLine;
    if Want[3] then S := S + Space + 'Julia ' + JuliaChange + ' (then compiled: a few minutes)' + NewLine;
    AddMemo(Result, 'Parts to replace:' + NewLine + S + Space + 'The other parts stay as they are.', NewLine);
  end;
  AddMemo(Result, JuliaNote(Space, NewLine), NewLine);
end;

function PrepareToInstall(var NeedsRestart: Boolean): String;
var Uninst: String; Code: Integer;
begin
  Result := '';
  // a silent setup shows no Parts page: the default choice
  if not Decided then DecideParts;
  if OldInstall(Uninst) then begin
    WizardForm.StatusLabel.Caption := 'Removing MuJoCo Lab (the earlier name of KinetusLab)...';
    if not Exec(Uninst, '/VERYSILENT /SUPPRESSMSGBOXES /NORESTART', '', SW_HIDE, ewWaitUntilTerminated, Code) or (Code <> 0) then
      Result := 'MuJoCo Lab (the earlier version of KinetusLab) could not be removed. Close it, uninstall it from ' +
                'Settings > Apps, then run this setup again.';
  end;
end;

[Run]
; the Julia step after installing (its [Code] uses the parts above, so it comes last)
#include "julia_progress.iss"
