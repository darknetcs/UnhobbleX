// The user's shortcuts, shared with Shortcuts.cs. No game INI edits or protocol offsets.
// The panel keeps them in its own data folder and copies them next to this loader (or the mini-game's exe) as unhobblex_shortcuts.txt,
// so the game never looks outside its own folder. No file: the default keys.
#ifndef PAR_SHORTCUTS_H
#define PAR_SHORTCUTS_H
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
enum { PK_PREV, PK_NEXT, PK_OVERLAY, PK_DETAILS, PK_TOGGLE, PK_POSITION,
       PK_RECORD, PK_RISE, PK_DESCEND, PK_BOOST, PK_CANCEL,
       PK_FORWARD, PK_BACK, PK_LEFT, PK_RIGHT, PK_COUNT };
#define PK_ENABLED 0x10000u
static unsigned pk_values[PK_COUNT] = {0x10074,0x10075,0x10077,0x10076,0x350,0x34d,
    VK_F9,0x10020,0x10043,0x10010,0x10011,0x10057,0x10053,0x10041,0x10044};
static int pk_flight=1;
static SRWLOCK pk_lock = SRWLOCK_INIT;
static DWORD pk_check;
static int pk_loaded;
// Set for a game that uses F6 itself (par_ctl_f6_is_the_games).  The standard next-mode key then moves to F5 and the standard previous-mode key to F4, also when
// they come from the panel's file, which holds every key once the user has changed one.  Keys the user chose stay, and nothing moves onto one of them.
static int pk_f6_taken;
static __inline unsigned pk_without_f6(const unsigned *v,int action,int flight)
{
    unsigned prev=v[PK_PREV]==0x10074u?0x10073u:v[PK_PREV];
    if((action!=PK_PREV && action!=PK_NEXT) || v[PK_NEXT]!=0x10075u)return v[action];
    for(int i=PK_NEXT+1;i<PK_COUNT;i++)
        if((v[i]&PK_ENABLED) && (i<PK_RISE || flight) && (v[i]==0x10074u || (v[i]==0x10073u && prev!=v[PK_PREV])))return v[action];
    return action==PK_PREV?prev:0x10074u;
}
static __inline unsigned par_shortcut(int action)
{
    unsigned result;
    AcquireSRWLockExclusive(&pk_lock);
    DWORD now=GetTickCount();
    if (!pk_loaded || (DWORD)(now-pk_check)>=500) {
        static wchar_t path[32768]; char text[2048]; DWORD n=0;
        pk_loaded=1; pk_check=now;
        static int have_path; HMODULE self=NULL;
        if(!have_path && GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,(LPCWSTR)(const void*)&pk_check,&self)) {
            DWORD len=GetModuleFileNameW(self,path,32768-64); wchar_t *slash=len && len<32768-64 ? wcsrchr(path,L'\\') : NULL;
            if(slash) {wcscpy_s(slash+1,32768-(size_t)(slash+1-path),L"unhobblex_shortcuts.txt");have_path=1;}
        }
        if(have_path) {
            HANDLE file=CreateFileW(path,GENERIC_READ,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,NULL,OPEN_EXISTING,0,NULL);
            if(file!=INVALID_HANDLE_VALUE) {
                if(ReadFile(file,text,sizeof(text)-1,&n,NULL) && n<sizeof(text)-1) {
                    unsigned values[PK_COUNT]; int flight, used=0, valid=1; char *next=NULL;
                    text[n]=0;
                    char *line=strtok_s(text,"\r\n",&next);
                    if(!line || strcmp(line,"UnhobbleX shortcuts 1")) valid=0;
                    line=strtok_s(NULL,"\r\n",&next);
                    if(!line || sscanf_s(line,"flight %d",&flight)!=1 || (flight!=0 && flight!=1))valid=0;
                    while(valid && (line=strtok_s(NULL,"\r\n",&next))!=NULL) {
                        int id; unsigned v;
                        if(sscanf_s(line,"%d %u",&id,&v)!=2 || id!=used || id>=PK_COUNT || (v & ~0x107ffu) || (v&255)<8
                            || (id>=PK_RISE && (v&0x700)) || (id<PK_RISE && ((v&255)==VK_CONTROL || (v&255)==VK_SHIFT || (v&255)==VK_MENU))) {valid=0;break;}
                        values[used++]=v;
                    }
                    if(valid && used==PK_COUNT) {
                        for(int i=0;i<PK_COUNT;i++)for(int j=0;j<i;j++)
                            if((values[i]&PK_ENABLED) && (values[j]&PK_ENABLED) && (i<PK_RISE || flight)
                                && !((values[i]^values[j])&(i>=PK_RISE?0xffu:0x7ffu)))valid=0;
                        if(valid){memcpy(pk_values,values,sizeof(values));pk_flight=flight;}
                    }
                }
                CloseHandle(file);
            }
        }
    }
    result=action>=0 && action<PK_COUNT ? pk_f6_taken ? pk_without_f6(pk_values,action,pk_flight) : pk_values[action] : 0;
    if(action>=PK_RISE && !pk_flight) result &= ~PK_ENABLED;
    ReleaseSRWLockExclusive(&pk_lock);
    return result;
}
static __inline int par_shortcut_enabled(int action) {return (par_shortcut(action)&PK_ENABLED)!=0;}
static __inline int par_shortcut_down(int action)
{
    unsigned binding=par_shortcut(action), key=binding&255;
    if(!(binding&PK_ENABLED) || !(GetAsyncKeyState(key)&0x8000))return 0;
    // Held flight controls must compose (e.g. Shift+W+Space).
    if(action>=PK_RISE)return 1;
    unsigned mods=((GetAsyncKeyState(VK_MENU)&0x8000)?0x100:0)
        |((GetAsyncKeyState(VK_CONTROL)&0x8000)?0x200:0)
        |((GetAsyncKeyState(VK_SHIFT)&0x8000)?0x400:0);
    return mods==(binding&0x700);
}
#endif
