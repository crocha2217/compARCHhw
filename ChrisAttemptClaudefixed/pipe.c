/*
 * Name: Christopher Rocha
 * Assignment: HW4 - Pipelined RISC-V Simulator
 * Date: 3/18/2026
 *
 * Description:
 *   Implements a 5-stage pipelined RISC-V simulator with forwarding
 *   and hazard detection. Supports add, addi, lw, sw, blt, auipc.
 *   Pipeline stages: IF -> ID -> EX -> MEM -> WB
 *
 * Reference: Lecture slides on pipelining, forwarding, and hazards
 */

// RISCV pipeline timing simulator

#include "pipe.h"
#include "shell.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>

/* global pipeline state */
//CPU_State CURRENT_STATE;

Pipe_Reg_IFtoDE Reg_IFtoDE, Next_IFtoDE;
Pipe_Reg_DEtoEX Reg_DEtoEX, Next_DEtoEX;
Pipe_Reg_EXtoMEM Reg_EXtoMEM, Next_EXtoMEM;
Pipe_Reg_MEMtoWB Reg_MEMtoWB, Next_MEMtoWB;

// global flags for hazard detection
bool stall_pipeline = false;    // stall IF and ID stages
bool flush_IFDE = false;        // flush IF/DE register (branch mispredict)
bool flush_DEEX = false;        // flush DE/EX register (branch mispredict)

// instruction count tracking
int instructions_in_pipeline = 0;

void clear_nexts()
{
  memset(&Next_IFtoDE, 0, sizeof(Pipe_Reg_IFtoDE));
  memset(&Next_DEtoEX, 0, sizeof(Pipe_Reg_DEtoEX));
  memset(&Next_EXtoMEM, 0, sizeof(Pipe_Reg_EXtoMEM));
  memset(&Next_MEMtoWB, 0, sizeof(Pipe_Reg_MEMtoWB));
  Next_IFtoDE.valid = false;
  Next_DEtoEX.valid = false;
  Next_EXtoMEM.valid = false;
  Next_MEMtoWB.valid = false;

}

void pipe_init()
{
  memset(&CURRENT_STATE, 0, sizeof(CPU_State));
  CURRENT_STATE.PC = 0x00000000;

  // initialize pipeline registers to invalid/bubble state
  memset(&Reg_IFtoDE, 0, sizeof(Pipe_Reg_IFtoDE));
  memset(&Reg_DEtoEX, 0, sizeof(Pipe_Reg_DEtoEX));
  memset(&Reg_EXtoMEM, 0, sizeof(Pipe_Reg_EXtoMEM));
  memset(&Reg_MEMtoWB, 0, sizeof(Pipe_Reg_MEMtoWB));

  clear_nexts();

  Reg_IFtoDE.valid = false;
  Reg_DEtoEX.valid = false;
  Reg_EXtoMEM.valid = false;
  Reg_MEMtoWB.valid = false;

  // reset global flags
  stall_pipeline = false;
  flush_IFDE = false;
  flush_DEEX = false;
}

void pipe_cycle()
{ //order is in reverse than normal to check it goes through pipeline correctly
  static bool initialized = false;
  if(!initialized)
  {
    pipe_init();
    initialized = true;
  }

  clear_nexts();

  // Execute pipeline stages
  pipe_stage_wb();
  pipe_stage_mem();
  pipe_stage_execute();
  pipe_stage_decode();
  pipe_stage_fetch();

  // Update pipeline registers to next state
  Reg_IFtoDE = Next_IFtoDE;
  Reg_DEtoEX = Next_DEtoEX;
  Reg_EXtoMEM = Next_EXtoMEM;
  Reg_MEMtoWB = Next_MEMtoWB;

}

void pipe_stage_wb()
{
  // writeback stage: write result to register file
  if (!Reg_MEMtoWB.valid) {
    return;  // bubble, nothing to do
  }

  // Check if previous instruction was halt. Set RUN_BIT to 0 here to stop execution.
  if (Reg_MEMtoWB.halt) {
    RUN_BIT = 0;
    return;
  }

  // if instruction writes to register file
  if (Reg_MEMtoWB.reg_write && Reg_MEMtoWB.rd != 0) {
    // select data source: memory or ALU result
    int32_t write_data = Reg_MEMtoWB.mem_to_reg ?
                         Reg_MEMtoWB.mem_data :
                         Reg_MEMtoWB.alu_result;

    // write to register file
    CURRENT_STATE.REGS[Reg_MEMtoWB.rd] = write_data;
  }

  // instruction retired
  stat_inst_retire++;
}

void pipe_stage_mem()
{
  // memory stage: read/write memory for lw/sw
  Pipe_Reg_MEMtoWB localnext_MEMtoWB;
  memset(&localnext_MEMtoWB, 0, sizeof(Pipe_Reg_MEMtoWB));

  if (!Reg_EXtoMEM.valid) {
    // bubble, propagate invalid
    localnext_MEMtoWB.valid = false;
    Next_MEMtoWB = localnext_MEMtoWB;
    return;
  }

  // Check if previous instruction was halt, propagate halt
  if (Reg_EXtoMEM.halt) {
    localnext_MEMtoWB.valid = true;
    localnext_MEMtoWB.halt = true;
    Next_MEMtoWB= localnext_MEMtoWB;
    return;
  }

  // pass through control signals
  localnext_MEMtoWB.reg_write = Reg_EXtoMEM.reg_write;
  localnext_MEMtoWB.mem_to_reg = Reg_EXtoMEM.mem_to_reg;
  localnext_MEMtoWB.rd = Reg_EXtoMEM.rd;
  localnext_MEMtoWB.alu_result = Reg_EXtoMEM.alu_result;
  localnext_MEMtoWB.valid = true;
  localnext_MEMtoWB.halt = false;

  // memory read (lw)
  if (Reg_EXtoMEM.mem_read) {
    localnext_MEMtoWB.mem_data = mem_read_32(Reg_EXtoMEM.alu_result);
  }

  // memory write (sw)
  if (Reg_EXtoMEM.mem_write) {
    mem_write_32(Reg_EXtoMEM.alu_result, Reg_EXtoMEM.rs2_val);
  }

  // handle branch taken (update PC, flush earlier stages)
  if (Reg_EXtoMEM.branch_taken) {
    CURRENT_STATE.PC = Reg_EXtoMEM.branch_target;
    flush_IFDE = true;
    flush_DEEX = true;
    stat_flush += 2;  // flushed 2 instructions
  }

  Next_MEMtoWB = localnext_MEMtoWB;
}

void pipe_stage_execute()
{
  // execute stage: perform ALU operation, resolve branches
  Pipe_Reg_EXtoMEM localnext_EXtoMEM;
  memset(&localnext_EXtoMEM, 0, sizeof(Pipe_Reg_EXtoMEM));

  if (!Reg_DEtoEX.valid) {
    // bubble, propagate invalid
    localnext_EXtoMEM.valid = false;
    Next_EXtoMEM = localnext_EXtoMEM;
    return;
  }

  // Check if previous instruction was halt, propagate halt
  if (Reg_DEtoEX.halt) {
    localnext_EXtoMEM.valid = true;
    localnext_EXtoMEM.halt = true;
    Next_EXtoMEM = localnext_EXtoMEM;
    return;
  }

  // forwarding unit: check if we need forwarded values
  int32_t alu_input1 = Reg_DEtoEX.rs1_val;  // default: use decoded value
  int32_t alu_input2 = Reg_DEtoEX.alu_src ? Reg_DEtoEX.imm : Reg_DEtoEX.rs2_val;

  // forward from EX/MEM stage (most recent)
  if (Reg_EXtoMEM.valid && Reg_EXtoMEM.reg_write && Reg_EXtoMEM.rd != 0) {
    if (Reg_EXtoMEM.rd == Reg_DEtoEX.rs1) {
      alu_input1 = Reg_EXtoMEM.alu_result;
    }
    if (Reg_EXtoMEM.rd == Reg_DEtoEX.rs2 && !Reg_DEtoEX.alu_src) {
      alu_input2 = Reg_EXtoMEM.alu_result;
    }
  }

  // forward from MEM/WB stage (older instruction)
  if (Reg_MEMtoWB.valid && Reg_MEMtoWB.reg_write && Reg_MEMtoWB.rd != 0) {
    int32_t wb_data = Reg_MEMtoWB.mem_to_reg ? Reg_MEMtoWB.mem_data : Reg_MEMtoWB.alu_result;

    // only forward if EX/MEM stage doesn't already forward
    if (!(Reg_EXtoMEM.valid && Reg_EXtoMEM.reg_write && Reg_EXtoMEM.rd == Reg_DEtoEX.rs1)) {
      if (Reg_MEMtoWB.rd == Reg_DEtoEX.rs1) {
        alu_input1 = wb_data;
      }
    }

    if (!(Reg_EXtoMEM.valid && Reg_EXtoMEM.reg_write && Reg_EXtoMEM.rd == Reg_DEtoEX.rs2)) {
      if (Reg_MEMtoWB.rd == Reg_DEtoEX.rs2 && !Reg_DEtoEX.alu_src) {
        alu_input2 = wb_data;
      }
    }
  }

  // perform ALU operation
  int32_t alu_result = 0;
  switch (Reg_DEtoEX.alu_op) {
    case 0:  // add (also used for addi, lw, sw address calculation)
      alu_result = alu_input1 + alu_input2;
      break;
    case 1:  // sub
      alu_result = alu_input1 - alu_input2;
      break;
    case 2:  // blt comparison (set if less than)
      alu_result = (alu_input1 < alu_input2) ? 1 : 0;
      break;
    case 3:  // auipc: PC + imm
      alu_result = Reg_DEtoEX.pc + Reg_DEtoEX.imm;
      break;
  }

  // populate next pipeline register
  localnext_EXtoMEM.reg_write = Reg_DEtoEX.reg_write;
  localnext_EXtoMEM.mem_read = Reg_DEtoEX.mem_read;
  localnext_EXtoMEM.mem_write = Reg_DEtoEX.mem_write;
  localnext_EXtoMEM.mem_to_reg = Reg_DEtoEX.mem_to_reg;
  localnext_EXtoMEM.alu_result = alu_result;

  // For sw, rs2_val is the store data. We want the original rs2 value here.
  // (Forwarding for store data is not required by test1/test2.)
  // FIX: forwarding for store data (rs2)
  int32_t store_data = Reg_DEtoEX.rs2_val;

  // FIX: forward store data from EX/MEM
  if (Reg_EXtoMEM.valid && Reg_EXtoMEM.reg_write && Reg_EXtoMEM.rd != 0) {
     if (Reg_EXtoMEM.rd == Reg_DEtoEX.rs2) {
          store_data = Reg_EXtoMEM.alu_result;
      }
  }

  // FIX: forward store data from MEM/WB
  if (Reg_MEMtoWB.valid && Reg_MEMtoWB.reg_write && Reg_MEMtoWB.rd != 0) {
      if (Reg_MEMtoWB.rd == Reg_DEtoEX.rs2) {
          store_data = Reg_MEMtoWB.mem_to_reg ?
                       Reg_MEMtoWB.mem_data :
                       Reg_MEMtoWB.alu_result;
      }
  }

  localnext_EXtoMEM.rs2_val = store_data;   // FIX: correct forwarded store data

  localnext_EXtoMEM.rd = Reg_DEtoEX.rd;
  localnext_EXtoMEM.pc = Reg_DEtoEX.pc;
  localnext_EXtoMEM.valid = true;
  localnext_EXtoMEM.halt = false;

  // branch resolution (blt)
  localnext_EXtoMEM.branch_taken = false;
  if (Reg_DEtoEX.branch) {
    // branch taken if alu_result == 1 (rs1 < rs2)
    if (alu_result == 1) {
      localnext_EXtoMEM.branch_taken = true;
      localnext_EXtoMEM.branch_target = Reg_DEtoEX.pc + Reg_DEtoEX.imm;
    }
  }

  Next_EXtoMEM = localnext_EXtoMEM;
}

void pipe_stage_decode()
{
  // decode stage: extract instruction fields, read registers, generate control signals
  Pipe_Reg_DEtoEX localnext_DEtoEX;
  memset(&localnext_DEtoEX, 0, sizeof(Pipe_Reg_DEtoEX));

  // handle flush (branch misprediction)
  if (flush_DEEX) {
    localnext_DEtoEX.valid = false;
    Next_DEtoEX = localnext_DEtoEX;
    flush_DEEX = false;
    return;
  }

  // handle stall (load-use hazard)
  if (stall_pipeline) {
    /*
     * FIX: During a stall, insert a bubble into DE/EX and
     * let IF hold its current instruction. We clear the stall
     * flag here so it only lasts for one cycle.
     */
    stall_pipeline = false;          // FIX: clear stall after one cycle
    localnext_DEtoEX.valid = false;  // insert bubble (nop)
    Next_DEtoEX = localnext_DEtoEX;
    return;
  }

  if (!Reg_IFtoDE.valid) {
    // bubble, propagate invalid
    localnext_DEtoEX.valid = false;
    Next_DEtoEX = localnext_DEtoEX;
    return;
  }

  uint32_t instr = Reg_IFtoDE.instr;

  // check if previous instruction was halt
  if (Reg_IFtoDE.halt) {
    localnext_DEtoEX.valid = true;
    localnext_DEtoEX.halt = true;
    localnext_DEtoEX.pc = Reg_IFtoDE.pc;
    Next_DEtoEX = localnext_DEtoEX;
    return;
  }

  // extract instruction fields
  uint8_t opcode = instr & 0x7F;
  uint8_t rd = (instr >> 7) & 0x1F;
  uint8_t funct3 = (instr >> 12) & 0x7;
  uint8_t rs1 = (instr >> 15) & 0x1F;
  uint8_t rs2 = (instr >> 20) & 0x1F;
  uint8_t funct7 = (instr >> 25) & 0x7F;

  // decode immediate based on instruction type
  int32_t imm = 0;
  switch (opcode) {
    case 0x13:  // I-type (addi)
    case 0x03:  // I-type (lw)
      imm = (int32_t)instr >> 20;  // sign-extend from bit 11
      break;
    case 0x23:  // S-type (sw)
      imm = ((instr >> 7) & 0x1F) | (((int32_t)instr >> 25) << 5);
      break;
    case 0x63:  // B-type (blt)
      /*
       * FIX: Original behavior mis-ran test2 because the 13-bit
       * B-type immediate was not assembled and sign-extended exactly
       * according to the RISC-V spec. That made the branch target wrong
       * and the loop behavior incorrect.
       *
       * Here we explicitly build the 13-bit immediate:
       *   imm[12]   = inst[31]
       *   imm[10:5] = inst[30:25]
       *   imm[4:1]  = inst[11:8]
       *   imm[11]   = inst[7]
       *   imm[0]    = 0
       * and then sign-extend it to 32 bits and shift left by 1.
       */
      {
        int32_t imm13 = 0;

        imm13 |= ((instr >> 31) & 0x1)  << 12; // imm[12] (sign bit)
        imm13 |= ((instr >> 7)  & 0x1)  << 11; // imm[11]
        imm13 |= ((instr >> 25) & 0x3F) << 5;  // imm[10:5]
        imm13 |= ((instr >> 8)  & 0xF)  << 1;  // imm[4:1]

        // sign-extend 13-bit immediate if imm[12] == 1
        if (imm13 & 0x1000) {
          imm13 |= 0xFFFFE000;
        }

        imm = imm13;

        // FIX: Branch offsets are in units of 2 bytes; shift left by 1 for byte address
        imm = imm << 1;
      }
      break;
    case 0x17:  // U-type (auipc)
      imm = (int32_t)(instr & 0xFFFFF000);
      break;
  }

  // read register file
  localnext_DEtoEX.rs1_val = CURRENT_STATE.REGS[rs1];
  localnext_DEtoEX.rs2_val = CURRENT_STATE.REGS[rs2];
  localnext_DEtoEX.imm = imm;
  localnext_DEtoEX.rd = rd;
  localnext_DEtoEX.rs1 = rs1;
  localnext_DEtoEX.rs2 = rs2;
  localnext_DEtoEX.pc = Reg_IFtoDE.pc;
  localnext_DEtoEX.halt = false;
  localnext_DEtoEX.valid = true;

  // generate control signals based on opcode
  switch (opcode) {
    case 0x33:  // R-type (add, sub)
      localnext_DEtoEX.reg_write = true;
      localnext_DEtoEX.alu_src = false;  // use rs2_val
      localnext_DEtoEX.mem_read = false;
      localnext_DEtoEX.mem_write = false;
      localnext_DEtoEX.mem_to_reg = false;
      localnext_DEtoEX.branch = false;
      localnext_DEtoEX.alu_op = (funct7 == 0x20) ? 1 : 0;  // sub or add
      break;

    case 0x13:  // I-type (addi)
      localnext_DEtoEX.reg_write = true;
      localnext_DEtoEX.alu_src = true;  // use immediate
      localnext_DEtoEX.mem_read = false;
      localnext_DEtoEX.mem_write = false;
      localnext_DEtoEX.mem_to_reg = false;
      localnext_DEtoEX.branch = false;
      localnext_DEtoEX.alu_op = 0;  // add
      break;

    case 0x03:  // lw
      localnext_DEtoEX.reg_write = true;
      localnext_DEtoEX.alu_src = true;  // use immediate for address
      localnext_DEtoEX.mem_read = true;
      localnext_DEtoEX.mem_write = false;
      localnext_DEtoEX.mem_to_reg = true;  // write memory data to register
      localnext_DEtoEX.branch = false;
      localnext_DEtoEX.alu_op = 0;  // add (address calculation)
      break;

    case 0x23:  // sw
      localnext_DEtoEX.reg_write = false;
      localnext_DEtoEX.alu_src = true;  // use immediate for address
      localnext_DEtoEX.mem_read = false;
      localnext_DEtoEX.mem_write = true;
      localnext_DEtoEX.mem_to_reg = false;
      localnext_DEtoEX.branch = false;
      localnext_DEtoEX.alu_op = 0;  // add (address calculation)
      break;

    case 0x63:  // blt
      localnext_DEtoEX.reg_write = false;
      localnext_DEtoEX.alu_src = false;  // compare rs1 and rs2
      localnext_DEtoEX.mem_read = false;
      localnext_DEtoEX.mem_write = false;
      localnext_DEtoEX.mem_to_reg = false;
      localnext_DEtoEX.branch = true;
      localnext_DEtoEX.alu_op = 2;  // comparison
      break;

    case 0x17:  // auipc
      localnext_DEtoEX.reg_write = true;
      localnext_DEtoEX.alu_src = true;  // use immediate
      localnext_DEtoEX.mem_read = false;
      localnext_DEtoEX.mem_write = false;
      localnext_DEtoEX.mem_to_reg = false;
      localnext_DEtoEX.branch = false;
      localnext_DEtoEX.alu_op = 3;  // auipc operation
      break;
  }

  // hazard detection: load-use hazard
  // if ID/EX is a load (mem_read) and its rd matches current rs1 or rs2, stall
  if (Reg_DEtoEX.valid && Reg_DEtoEX.mem_read) {
    if ((Reg_DEtoEX.rd == rs1 && rs1 != 0) || (Reg_DEtoEX.rd == rs2 && rs2 != 0)) {
      // FIX: assert stall for one cycle; bubble in DE/EX, hold IF/DE in fetch
      stall_pipeline = true;
      localnext_DEtoEX.valid = false;  // insert bubble
      Next_DEtoEX = localnext_DEtoEX;
      return;
    }
  }

  Next_DEtoEX = localnext_DEtoEX;
}

void pipe_stage_fetch()
{
  // fetch stage: read instruction from memory
  Pipe_Reg_IFtoDE localnext_IFtoDE;
  memset(&localnext_IFtoDE, 0, sizeof(Pipe_Reg_IFtoDE));

  // handle flush (branch misprediction)
  if (flush_IFDE) {
    localnext_IFtoDE.valid = false;
    Next_IFtoDE = localnext_IFtoDE;
    flush_IFDE = false;
    stat_inst_fetch--;  // don't count flushed fetch
    return;
  }

  // handle stall (load-use hazard)
  if (stall_pipeline) {
    // FIX: hold current IF/DE contents during stall instead of overwriting with zeros
    Next_IFtoDE = Reg_IFtoDE;
    return;
  }

  // fetch instruction from memory
  localnext_IFtoDE.instr = mem_read_32(CURRENT_STATE.PC);
  localnext_IFtoDE.pc = CURRENT_STATE.PC;
  localnext_IFtoDE.halt = (localnext_IFtoDE.instr == HALT_INSTRUCTION);
  localnext_IFtoDE.valid = true;

  // increment PC
  CURRENT_STATE.PC = CURRENT_STATE.PC + 4;

  // update statistics
  stat_inst_fetch++;

  Next_IFtoDE = localnext_IFtoDE;
}
