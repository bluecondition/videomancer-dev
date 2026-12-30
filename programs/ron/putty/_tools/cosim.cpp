// cosim.cpp: runs the program with a dark picture and prints every word the processor sends out: "F" = a field starts, "T" = a line has ended, "O <mask> <value> <clock>"
#include "Vprogram_top.h"
#include "Vprogram_top___024root.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
int main(int argc, char** argv) {
  VerilatedContext ctx; ctx.randReset(2); ctx.randSeed(7);
  Vprogram_top* t = new Vprogram_top(&ctx);
  int W = atoi(argv[1]), H = atoi(argv[2]), HT = atoi(argv[3]), VT = atoi(argv[4]), HA = atoi(argv[5]), NF = atoi(argv[6]);
  for (int w = 0; w < 10; w++) t->registers_in[w] = 0;
  for (int i = 0; i < 9; i++) { int v = atoi(argv[7 + i]); for (int b = 0; b < 10; b++) if (v >> b & 1) { int k = REGBIT(i, b); t->registers_in[k >> 5] |= 1u << (k & 31); } }
  bool mem = argc > 16; long clk = 0, last = 0; int vb = VT - H;
  auto tick = [&](int av, int hs, int vs) {
    t->data_in__05by__05d = 64; t->data_in__05bu__05d = 512; t->data_in__05bv__05d = 512; t->data_in__05bavid__05d = av; t->data_in__05bhsync_n__05d = hs; t->data_in__05bvsync_n__05d = vs; t->data_in__05bfield_n__05d = 1;
    t->clk = 0; t->eval();
    auto r = t->rootp;
    if (r->program_top__DOT__s_fld) { printf("F %ld\n", clk - last); last = clk; }
    if (r->program_top__DOT__s_tick) { printf("T %ld\n", clk - last); last = clk; }
    if (r->program_top__DOT__c_ow) printf("O %d %d %ld\n", (int)(r->program_top__DOT__c_ir & 511), (int)(r->program_top__DOT__c_a & 0x3FFFF), clk - last);
    if (mem && r->program_top__DOT__c_we) printf("M %d %d\n", (int)r->program_top__DOT__c_wa, (int)(r->program_top__DOT__c_a & 0xFFFF));
    t->clk = 1; t->eval(); clk++; };
  for (int fl = 0; fl < NF; fl++) for (int ln = -vb; ln < H; ln++) for (int x = 0; x < HT; x++) tick(ln >= 0 && x >= HA && x < HA + W, x >= 40, !(ln >= -vb + 2 && ln < -vb + 5));
  delete t; return 0;
}
