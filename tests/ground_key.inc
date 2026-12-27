/* Four samples per edge. A held switch at reset cannot initiate a run. */
static int ground_start_key(unsigned char *state,unsigned char *ticks,int down) {
    int expected=*state==1;
    if(down!=expected) { *ticks=0; return 0; }
    if(++*ticks<4) return 0;
    *ticks=0;
    if(*state==2) { *state=1; return 1; }
    ++*state;
    return 0;
}
