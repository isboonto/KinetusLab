; Included by kinetuslab.iss: run precompile_julia.cmd after the files are installed and show its
; progress (the bar and "Compiled 87 of 262 packages - 3 min 05 s - last: GLMakie"), so the several
; minutes it takes do not look like a hang. The total comes from the build (build_installer.ps1 counts
; the packages it compiled when it checked the bundle: julia\precompile_total.txt, two lines: the
; number and the compiled\vX.Y folder name). The cmd writes julia\precompile_done.txt when it ends.
; While it runs, the page plays the app's pendulum swinging (anim\pend00..23.bmp, drawn by a script:
; 32-bit premultiplied BMPs) so that it is plain the installer is working.

#define AnimDir AddBackslash(ExtractFilePath(__PATHFILENAME__)) + "anim"

[Files]
Source: "{#AnimDir}\pend*.bmp"; DestDir: "{tmp}"; Flags: dontcopy

[Code]
const
  ANIM_FRAMES = 24;
function GetTickCount: DWord; external 'GetTickCount@kernel32.dll stdcall';

function IsVerySilent: Boolean;
var
  I: Integer;
begin
  Result := False;
  for I := 1 to ParamCount do
    if CompareText(ParamStr(I), '/VERYSILENT') = 0 then
      Result := True;
end;

// the package folders in Dir and the name of the newest one
function CountPackages(const Dir: String; var Newest: String): Integer;
var
  R: TFindRec;
  Hi, Lo: Cardinal;
begin
  Result := 0;
  Newest := '';
  Hi := 0;
  Lo := 0;
  if FindFirst(Dir + '\*', R) then
  try
    repeat
      if ((R.Attributes and FILE_ATTRIBUTE_DIRECTORY) <> 0) and (R.Name <> '.') and (R.Name <> '..') then
      begin
        Result := Result + 1;
        if (R.LastWriteTime.dwHighDateTime > Hi) or ((R.LastWriteTime.dwHighDateTime = Hi) and (R.LastWriteTime.dwLowDateTime > Lo)) then
        begin
          Hi := R.LastWriteTime.dwHighDateTime;
          Lo := R.LastWriteTime.dwLowDateTime;
          Newest := R.Name;
        end;
      end;
    until not FindNext(R);
  finally
    FindClose(R);
  end;
end;

function MinSec(Ms: Cardinal): String;
var
  S: Cardinal;
begin
  S := Ms div 1000;
  if S < 60 then
    Result := Format('%d s', [S])
  else
    Result := Format('%d min %.2d s', [S div 60, S mod 60]);
end;

procedure PrepareJulia;
var
  Cmd, Done, CompiledDir, Newest, Line: String;
  Lines: TArrayOfString;
  Page: TOutputProgressWizardPage;
  Total, N, N0, Code, F, Tick: Integer;
  Desc, Newest0: String;
  Frames: array of TBitmap;
  Img: TBitmapImage;
  Marquee: Boolean;
  T0: Cardinal;
begin
  Cmd := ExpandConstant('{app}\precompile_julia.cmd');
  if not FileExists(Cmd) then
    Exit;
  Done := ExpandConstant('{app}\julia\precompile_done.txt');
  DeleteFile(Done);
  Total := 0;
  CompiledDir := '';
  if LoadStringsFromFile(ExpandConstant('{app}\julia\precompile_total.txt'), Lines) and (GetArrayLength(Lines) >= 2) then
  begin
    Total := StrToIntDef(Trim(Lines[0]), 0);
    CompiledDir := ExpandConstant('{app}\julia\depot\compiled\') + Trim(Lines[1]);
  end;
  if IsVerySilent then
  begin
    Exec(ExpandConstant('{cmd}'), '/C ""' + Cmd + '""', ExpandConstant('{app}'), SW_HIDE, ewWaitUntilTerminated, Code);
    Exit;
  end;
  // an update over an install that is already compiled: Julia keeps the packages that did not change
  // and compiles only the changed ones (measured: about 10 s when nothing changed)
  N0 := 0;
  Newest0 := '';
  if CompiledDir <> '' then
    N0 := CountPackages(CompiledDir, Newest0);
  if N0 > 0 then
    Desc := 'Julia is already compiled here: it checks its packages and compiles again only the ones that changed (usually seconds, a few minutes after a larger update).'
  else
    Desc := 'Julia compiles its packages for this PC once (several minutes). KinetusLab and Julia Editor start quickly afterwards.';
  Page := CreateOutputProgressPage('Preparing Julia', Desc);
  // the animation: the frames from {tmp}, below the bar
  SetArrayLength(Frames, 0);
  Img := nil;
  try
    ExtractTemporaryFiles('{tmp}\pend*.bmp');
    SetArrayLength(Frames, ANIM_FRAMES);
    for F := 0 to ANIM_FRAMES - 1 do
    begin
      Frames[F] := TBitmap.Create;
      Frames[F].LoadFromFile(ExpandConstant('{tmp}\') + Format('pend%.2d.bmp', [F]));
      Frames[F].AlphaFormat := afPremultiplied;
    end;
    Img := TBitmapImage.Create(Page);
    Img.Parent := Page.Surface;
    Img.Width := ScaleX(96);
    Img.Height := ScaleY(96);
    Img.Stretch := True;
    // the frames' transparent corners show this colour: the page's own
    Img.BackColor := Page.Surface.Color;
    Img.Left := (Page.SurfaceWidth - Img.Width) div 2;
    Img.Top := Page.ProgressBar.Top + Page.ProgressBar.Height + ScaleY(28);
    Img.Bitmap := Frames[0];
  except
    // no animation: the page still shows the progress
    Log('Preparing Julia: no animation: ' + GetExceptionMessage);
    Img := nil;
  end;
  // no count to show (an update, or no total): a moving bar instead
  Marquee := (N0 > 0) or (Total = 0);
  Page.Show;
  if Marquee then
  begin
    Page.ProgressBar.Style := npbstMarquee;
    Page.ProgressBar.Visible := True;
  end;
  try
    T0 := GetTickCount;
    F := 0;
    Tick := 0;
    if not Exec(ExpandConstant('{cmd}'), '/C ""' + Cmd + '""', ExpandConstant('{app}'), SW_HIDE, ewNoWait, Code) then
      Exit;
    while not FileExists(Done) do
    begin
      // give up waiting after an hour (the app still works; Julia then compiles at its first start)
      if GetTickCount - T0 > 3600000 then
        Break;
      // the next frame every 70 ms; the packages are counted every 4th frame
      if Img <> nil then
      begin
        F := (F + 1) mod ANIM_FRAMES;
        Img.Bitmap := Frames[F];
      end;
      Tick := Tick + 1;
      if (Tick mod 4) <> 1 then
      begin
        Sleep(70);
        Continue;
      end;
      N := 0;
      Newest := '';
      if CompiledDir <> '' then
        N := CountPackages(CompiledDir, Newest);
      if N0 > 0 then
      begin
        Line := Format('Checking the compiled packages  -  %s', [MinSec(GetTickCount - T0)]);
        if Newest = Newest0 then
          Newest := '';
      end
      else if Total > 0 then
      begin
        if N >= Total then
          N := Total - 1;
        Line := Format('Compiled %d of %d packages  -  %s', [N, Total, MinSec(GetTickCount - T0)]);
        Page.SetProgress(N, Total);
      end
      else
      begin
        Line := Format('Compiling the packages  -  %s', [MinSec(GetTickCount - T0)]);
      end;
      if Newest <> '' then
        Page.SetText(Line, 'Last compiled: ' + Newest)
      else if N0 > 0 then
        Page.SetText(Line, 'Packages that changed are compiled again.')
      else
        Page.SetText(Line, 'Starting Julia...');
      Sleep(70);
    end;
    if (Total > 0) and not Marquee then
      Page.SetProgress(Total, Total);
  finally
    Page.Hide;
    for F := 0 to GetArrayLength(Frames) - 1 do
      Frames[F].Free;
  end;
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if CurStep = ssPostInstall then begin
    WriteVersions;
    // Julia compiles only what changed: nothing to do when neither it nor KinetusLab.jl was replaced
    if Want[3] or Want[2] then
      PrepareJulia
    else
      Log('Julia and KinetusLab.jl unchanged: no compiling');
  end;
end;
