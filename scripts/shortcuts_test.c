// Reads unhobblex_shortcuts.txt next to the test exe, as the loader does next to itself; no games or desktop keyboard input.
#include <windows.h>
static short held[256];
static SHORT fake_key(int key) {return held[key&255];}
#define GetAsyncKeyState fake_key
#include "../loader/par_shortcuts.h"
#undef GetAsyncKeyState
#define CHECK(v) do {if(!(v)){printf("FAIL line %d\n",__LINE__);return 1;}checks++;}while(0)
int main(int argc,char **argv)
{
    int checks=0;
    (void)argc;(void)argv;
    char path[MAX_PATH];DWORD len=GetModuleFileNameA(NULL,path,MAX_PATH);char *slash=len && len<MAX_PATH-40?strrchr(path,'\\'):NULL;if(!slash)return 2;
    strcpy_s(slash+1,MAX_PATH-(size_t)(slash+1-path),"unhobblex_shortcuts.txt");DeleteFileA(path);
    CHECK(par_shortcut_enabled(PK_PREV));CHECK(!par_shortcut_enabled(PK_TOGGLE));CHECK(!par_shortcut_enabled(PK_RECORD));CHECK(par_shortcut_enabled(PK_RISE));
    held[VK_F5]=(short)0x8000;CHECK(par_shortcut_down(PK_PREV));
    held[VK_CONTROL]=(short)0x8000;CHECK(!par_shortcut_down(PK_PREV));held[VK_CONTROL]=0;
    FILE *f=NULL;fopen_s(&f,path,"w");if(!f)return 3;
    fprintf(f,"UnhobbleX shortcuts 1\nflight 1\n");
    for(int i=0;i<PK_COUNT;i++)fprintf(f,"%d %u\n",i,i==PK_PREV?0x1024bu:i==PK_TOGGLE?0x10350u:i==PK_RECORD?0x10079u:pk_values[i]);
    fclose(f);Sleep(550); // Running loaders pick up edits without a restart.
    CHECK(!par_shortcut_down(PK_PREV));held['K']=(short)0x8000;held[VK_CONTROL]=(short)0x8000;CHECK(par_shortcut_down(PK_PREV));
    held[VK_MENU]=(short)0x8000;CHECK(!par_shortcut_down(PK_PREV));held['P']=(short)0x8000;CHECK(par_shortcut_down(PK_TOGGLE));
    held[VK_SPACE]=(short)0x8000;held[VK_SHIFT]=(short)0x8000;held['W']=(short)0x8000;
    CHECK(par_shortcut_down(PK_RISE));CHECK(par_shortcut_down(PK_FORWARD));CHECK(par_shortcut_down(PK_BOOST));CHECK(par_shortcut_down(PK_CANCEL));
    held[VK_F10]=(short)0x8000;held[VK_MENU]=held[VK_CONTROL]=held[VK_SHIFT]=0;CHECK(par_shortcut_down(PK_RECORD));
    fopen_s(&f,path,"w");fprintf(f,"UnhobbleX shortcuts 1\nflight 0\n0 0\n");fclose(f);pk_loaded=0;
    CHECK(par_shortcut_enabled(PK_RECORD)); // Incomplete writes retain the last valid snapshot.
    fopen_s(&f,path,"w");fclose(f);pk_loaded=0;
    CHECK(par_shortcut_enabled(PK_RECORD)); // Empty/interrupted files must not fault the game.
    fopen_s(&f,path,"w");fprintf(f,"UnhobbleX shortcuts 1\nflight 1\n");
    for(int i=0;i<PK_COUNT;i++)fprintf(f,"%d %u\n",i,i==PK_NEXT?pk_values[PK_PREV]:pk_values[i]);fclose(f);pk_loaded=0;
    CHECK(par_shortcut(PK_NEXT)==0x10075u); // Duplicate active keys reject the whole snapshot.
    fopen_s(&f,path,"w");fprintf(f,"UnhobbleX shortcuts 1\nflight 0\n");for(int i=0;i<PK_COUNT;i++)fprintf(f,"%d %u\n",i,pk_values[i]&~PK_ENABLED);fclose(f);pk_loaded=0;
    CHECK(!par_shortcut_enabled(PK_PREV));CHECK(!par_shortcut_down(PK_RECORD));CHECK(!par_shortcut_down(PK_RISE));
    // A game that uses F6 itself: the standard mode keys become F4 / F5, the user's own keys stay.
#define KEYS(p,n,d) do {fopen_s(&f,path,"w");fprintf(f,"UnhobbleX shortcuts 1\nflight 1\n");for(int i=0;i<PK_COUNT;i++)fprintf(f,"%d %u\n",i,i==PK_PREV?(p):i==PK_NEXT?(n):i==PK_DETAILS?(d):std[i]);fclose(f);pk_loaded=0;} while(0)
#define MODE_KEYS(p,n) (par_shortcut(PK_PREV)==(p) && par_shortcut(PK_NEXT)==(n))
    {
        static const unsigned std[PK_COUNT]={0x10074,0x10075,0x10077,0x10076,0x350,0x34d,VK_F9,0x10020,0x10043,0x10010,0x10011,0x10057,0x10053,0x10041,0x10044};
        memset(held,0,sizeof(held));
        memcpy(pk_values,std,sizeof(std));pk_flight=1;DeleteFileA(path);pk_loaded=0;pk_f6_taken=1;
        CHECK(MODE_KEYS(0x10073u,0x10074u));CHECK(par_shortcut(PK_OVERLAY)==0x10077u && par_shortcut(PK_DETAILS)==0x10076u && par_shortcut(PK_RISE)==0x10020u);   // no file
        held[VK_F6]=(short)0x8000;CHECK(!par_shortcut_down(PK_NEXT) && !par_shortcut_down(PK_PREV));held[VK_F6]=0;
        held[VK_F5]=(short)0x8000;CHECK(par_shortcut_down(PK_NEXT) && !par_shortcut_down(PK_PREV));held[VK_F5]=0;
        held[VK_F4]=(short)0x8000;CHECK(par_shortcut_down(PK_PREV));held[VK_MENU]=(short)0x8000;CHECK(!par_shortcut_down(PK_PREV));held[VK_F4]=held[VK_MENU]=0;   // not Alt+F4
        KEYS(0x10074u,0x10075u,0x10079u);CHECK(MODE_KEYS(0x10073u,0x10074u));CHECK(par_shortcut(PK_DETAILS)==0x10079u);   // the panel's file with another key changed
        KEYS(0x1024bu,0x10075u,0x10076u);CHECK(MODE_KEYS(0x1024bu,0x10074u));                                            // own previous key
        KEYS(0x10074u,0x1024bu,0x10076u);CHECK(MODE_KEYS(0x10074u,0x1024bu));                                            // own next key: F6 is free already
        KEYS(0x10073u,0x10074u,0x10076u);CHECK(MODE_KEYS(0x10073u,0x10074u));                                            // F4 / F5 chosen
        KEYS(0x00074u,0x10075u,0x10076u);CHECK(MODE_KEYS(0x00074u,0x10074u));                                            // previous switched off
        KEYS(0x10074u,0x00075u,0x10076u);CHECK(MODE_KEYS(0x10074u,0x00075u));                                            // next switched off
        KEYS(0x10074u,0x10075u,0x10073u);CHECK(MODE_KEYS(0x10074u,0x10075u));                                            // F4 in use for something else
        KEYS(0x1024bu,0x10075u,0x10074u);CHECK(MODE_KEYS(0x1024bu,0x10075u));                                            // F5 in use
        KEYS(0x1024bu,0x10075u,0x10073u);CHECK(MODE_KEYS(0x1024bu,0x10074u));                                            // F4 in use, but not needed
        KEYS(0x10074u,0x10075u,0x10076u);pk_f6_taken=0;CHECK(MODE_KEYS(0x10074u,0x10075u));                              // every other game
    }
    DeleteFileA(path);
    printf("PASS: %d native shortcut checks\n",checks);return 0;
}
