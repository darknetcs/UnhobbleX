; UnhobbleX-Setup.nsi - the setup program for UnhobbleX (NSIS 3, Unicode).
; Build it with installer/build.sh, or run makensis yourself:
;   makensis /DPACKAGE=<package folder> /DVERSION=<x.y.z> [/DFILE_VERSION=<x.y.z.w>] [/DOUTFILE=<setup exe>] UnhobbleX-Setup.nsi
; The package folder has the layout of the release ZIP: UnhobbleX.exe, LICENSE, README.md, THIRD_PARTY_NOTICES.txt and UnhobbleX-files.
; Setup copies those files, then runs "UnhobbleX.exe --setup-all" to set up every supported game (see Cli.cs).
; The uninstaller runs "UnhobbleX.exe --remove-all" first, so every game gets its original files back.
; Switches: /S installs without questions. /NOGAMES leaves the games alone. /D=<folder> sets the install folder.

Unicode true
SetCompressor /SOLID lzma
RequestExecutionLevel admin
ManifestDPIAware true

!ifndef PACKAGE
  !error "Set PACKAGE to the folder that holds UnhobbleX.exe and UnhobbleX-files."
!endif
!ifndef VERSION
  !error "Set VERSION, for example /DVERSION=0.0.1"
!endif
!ifndef FILE_VERSION
  !define FILE_VERSION "${VERSION}.0"
!endif
!ifndef OUTFILE
  !define OUTFILE "UnhobbleX-Setup-${VERSION}.exe"
!endif

!define PRODUCT "UnhobbleX"
!define HOME_PAGE "https://github.com/villevu/UnhobbleX"
!define UNINSTALL_KEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\${PRODUCT}"
!define DATA_FOLDER "UnhobbleX-data"

Name "${PRODUCT} ${VERSION}"
OutFile "${OUTFILE}"
BrandingText "${PRODUCT} ${VERSION}"
InstallDir "$PROGRAMFILES64\${PRODUCT}"
InstallDirRegKey HKLM "${UNINSTALL_KEY}" "InstallLocation"
ShowInstDetails show
ShowUninstDetails show

VIProductVersion "${FILE_VERSION}"
VIAddVersionKey "ProductName" "${PRODUCT}"
VIAddVersionKey "FileDescription" "${PRODUCT} setup"
VIAddVersionKey "FileVersion" "${FILE_VERSION}"
VIAddVersionKey "ProductVersion" "${VERSION}"
VIAddVersionKey "LegalCopyright" "MIT License. Copyright (c) 2026 UnhobbleX authors"

!include "MUI2.nsh"
!include "LogicLib.nsh"
!include "Sections.nsh"
!include "FileFunc.nsh"
!insertmacro GetParameters
!insertmacro GetOptions

!define MUI_ICON "${PACKAGE}\UnhobbleX-files\assets\branding\unhobblex.ico"
!define MUI_UNICON "${PACKAGE}\UnhobbleX-files\assets\branding\unhobblex.ico"
!define MUI_ABORTWARNING

!define MUI_WELCOMEPAGE_TEXT "This program installs UnhobbleX on your PC.$\r$\n$\r$\nUnhobbleX makes old PhysX games use many CPU cores. Setup can also set up all your supported games in one step. You do not need to open the panel after that.$\r$\n$\r$\nClose your games before you continue.$\r$\n$\r$\nClick Next to continue."
!define MUI_DIRECTORYPAGE_TEXT_TOP "Setup installs UnhobbleX in the folder below. Windows does not let a standard user save files in Program Files. The panel then cannot keep its settings. To keep them, choose a folder that you own. Do this only on a PC that no one else uses."
!define MUI_FINISHPAGE_TEXT "Setup is complete.$\r$\n$\r$\nStart your games as usual. The UnhobbleX panel is optional.$\r$\n$\r$\nOn an NVIDIA graphics card, set the PhysX processor to CPU in the NVIDIA Control Panel."
!define MUI_FINISHPAGE_RUN "$INSTDIR\UnhobbleX.exe"
!define MUI_FINISHPAGE_RUN_TEXT "Open the UnhobbleX panel"
!define MUI_FINISHPAGE_RUN_NOTCHECKED

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_COMPONENTS
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

Section "UnhobbleX program" SecProgram
  SectionIn RO
  SetOutPath "$INSTDIR"
  File "${PACKAGE}\UnhobbleX.exe"
  File "${PACKAGE}\LICENSE"
  File "${PACKAGE}\README.md"
  File "${PACKAGE}\THIRD_PARTY_NOTICES.txt"
  SetOutPath "$INSTDIR\UnhobbleX-files"
  File /r "${PACKAGE}\UnhobbleX-files\*"
  SetOutPath "$INSTDIR"
  WriteUninstaller "$INSTDIR\Uninstall.exe"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "DisplayName" "${PRODUCT}"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "DisplayVersion" "${VERSION}"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "Publisher" "UnhobbleX authors"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "URLInfoAbout" "${HOME_PAGE}"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "DisplayIcon" "$INSTDIR\UnhobbleX.exe"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKLM "${UNINSTALL_KEY}" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteRegStr HKLM "${UNINSTALL_KEY}" "QuietUninstallString" '"$INSTDIR\Uninstall.exe" /S'
  WriteRegDWORD HKLM "${UNINSTALL_KEY}" "NoModify" 1
  WriteRegDWORD HKLM "${UNINSTALL_KEY}" "NoRepair" 1
SectionEnd

Section "Start menu shortcuts" SecShortcuts
  SetShellVarContext all
  CreateDirectory "$SMPROGRAMS\${PRODUCT}"
  CreateShortCut "$SMPROGRAMS\${PRODUCT}\${PRODUCT}.lnk" "$INSTDIR\UnhobbleX.exe"
  CreateShortCut "$SMPROGRAMS\${PRODUCT}\Uninstall ${PRODUCT}.lnk" "$INSTDIR\Uninstall.exe"
SectionEnd

Section "Set up all supported games" SecGames
  SetOutPath "$INSTDIR"
  DetailPrint "Setting up the supported games that Setup finds."
  nsExec::ExecToLog '"$INSTDIR\UnhobbleX.exe" --setup-all'
  Pop $0
  ${If} $0 == "0"
    DetailPrint "Games: done."
  ${Else}
    DetailPrint "Games: Setup did not set up every game. Result: $0."
    MessageBox MB_OK|MB_ICONEXCLAMATION "Setup did not set up every game.$\r$\n$\r$\nRead the lines in the details list. Close the games and run Setup again. You can also use Games / install in the UnhobbleX panel.$\r$\n$\r$\nThe log file is $INSTDIR\${DATA_FOLDER}\setup.log." /SD IDOK
  ${EndIf}
SectionEnd

!insertmacro MUI_FUNCTION_DESCRIPTION_BEGIN
  !insertmacro MUI_DESCRIPTION_TEXT ${SecProgram} "Installs UnhobbleX and the files that it needs."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecShortcuts} "Adds UnhobbleX to the Start menu."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecGames} "Sets up UnhobbleX in every supported game that Setup finds. Setup keeps a copy of each original file."
!insertmacro MUI_FUNCTION_DESCRIPTION_END

Function .onInit
  ClearErrors
  ${GetParameters} $0
  ${GetOptions} $0 "/NOGAMES" $1
  ${IfNot} ${Errors}
    !insertmacro UnselectSection ${SecGames}
  ${EndIf}
FunctionEnd

Section "Uninstall"
  SetOutPath "$TEMP"
  ; Put the original game files back before the program goes.
  ${If} ${FileExists} "$INSTDIR\UnhobbleX.exe"
    DetailPrint "Putting the original game files back."
    nsExec::ExecToLog '"$INSTDIR\UnhobbleX.exe" --remove-all'
    Pop $0
    ${If} $0 != "0"
      MessageBox MB_YESNO|MB_ICONEXCLAMATION|MB_DEFBUTTON2 "The uninstaller could not put the original files back in every game.$\r$\n$\r$\nRead the lines in the details list. Close the games and run the uninstaller again.$\r$\n$\r$\nRemove the program anyway?" /SD IDYES IDYES remove_program
      Abort
    ${EndIf}
  ${EndIf}
  remove_program:
  SetShellVarContext all
  Delete "$SMPROGRAMS\${PRODUCT}\${PRODUCT}.lnk"
  Delete "$SMPROGRAMS\${PRODUCT}\Uninstall ${PRODUCT}.lnk"
  RMDir "$SMPROGRAMS\${PRODUCT}"
  ${If} ${FileExists} "$INSTDIR\${DATA_FOLDER}\*.*"
    MessageBox MB_YESNO|MB_ICONQUESTION|MB_DEFBUTTON2 "Delete the UnhobbleX settings and benchmark runs?" /SD IDYES IDNO keep_data
    RMDir /r "$INSTDIR\${DATA_FOLDER}"
  ${EndIf}
  keep_data:
  RMDir /r "$INSTDIR\UnhobbleX-files"
  Delete /REBOOTOK "$INSTDIR\UnhobbleX.exe"
  Delete "$INSTDIR\LICENSE"
  Delete "$INSTDIR\README.md"
  Delete "$INSTDIR\THIRD_PARTY_NOTICES.txt"
  Delete "$INSTDIR\Uninstall.exe"
  RMDir /REBOOTOK "$INSTDIR"
  DeleteRegKey HKLM "${UNINSTALL_KEY}"
SectionEnd
