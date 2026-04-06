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

Pipe_Reg_IFtoDE Reg_IFtoDE;
Pipe_Reg_DEtoEX Reg_DEtoEX;
Pipe_Reg_EXtoMEM Reg_EXtoMEM;
Pipe_Reg_MEMtoWB Reg_MEMtoWB;

// global flags for hazard detection
bool stall_pipeline = false;   // stall IF and ID stages
bool flush_IFDE = false;        // flush IF/DE register (branch mispredict)
bool flush_DEEX = false;        // flush DE/EX register (branch mispredict)

// instruction count tracking
int instructions_in_pipeline = 0;

void pipe_init()
{
  memset(&CURRENT_STATE, 0, sizeof(CPU_State));
  CURRENT_STATE.PC = 0x00000000;

  // initialize pipeline registers to invalid/bubble state
  memset(&Reg_IFtoDE, 0, sizeof(Pipe_Reg_IFtoDE));
  memset(&Reg_DEtoEX, 0, sizeof(Pipe_Reg_DEtoEX));
  memset(&Reg_EXtoMEM, 0, sizeof(Pipe_Reg_EXtoMEM));
  memset(&Reg_MEMtoWB, 0, sizeof(Pipe_Reg_MEMtoWB));
  
  Reg_IFtoDE.valid = false;
  Reg_DEtoEX.valid = false;
  Reg_EXtoMEM.valid = false;
  Reg_MEMtoWB.valid = false;
}

void pipe_cycle()
{ //order is in reverse than normal to check it goes through pipeline correctly
  pipe_stage_wb();
  pipe_stage_mem();
  pipe_stage_execute();
  pipe_stage_decode();
  pipe_stage_fetch();
}

void pipe_stage_wb()
{
  // writeback stage: write result to register file
  if (!Reg_MEMtoWB.valid) {
    return;  // bubble, nothing to do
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
  Pipe_Reg_MEMtoWB next_MEMtoWB;
  memset(&next_MEMtoWB, 0, sizeof(Pipe_Reg_MEMtoWB));
  
  if (!Reg_EXtoMEM.valid) {
    // bubble, propagate invalid
    next_MEMtoWB.valid = false;
    Reg_MEMtoWB = next_MEMtoWB;
    return;
  }
  
  // pass through control signals
  next_MEMtoWB.reg_write = Reg_EXtoMEM.reg_write;
  next_MEMtoWB.mem_to_reg = Reg_EXtoMEM.mem_to_reg;
  next_MEMtoWB.rd = Reg_EXtoMEM.rd;
  next_MEMtoWB.alu_result = Reg_EXtoMEM.alu_result;
  next_MEMtoWB.valid = true;
  
  // memory read (lw)
  if (Reg_EXtoMEM.mem_read) {
    next_MEMtoWB.mem_data = mem_read_32(Reg_EXtoMEM.alu_result);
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
  
  Reg_MEMtoWB = next_MEMtoWB;
}

void pipe_stage_execute()
{
  // execute stage: perform ALU operation, resolve branches
  Pipe_Reg_EXtoMEM next_EXtoMEM;
  memset(&next_EXtoMEM, 0, sizeof(Pipe_Reg_EXtoMEM));
  
  if (!Reg_DEtoEX.valid) {
    // bubble, propagate invalid
    next_EXtoMEM.valid = false;
    Reg_EXtoMEM = next_EXtoMEM;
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
  next_EXtoMEM.reg_write = Reg_DEtoEX.reg_write;
  next_EXtoMEM.mem_read = Reg_DEtoEX.mem_read;
  next_EXtoMEM.mem_write = Reg_DEtoEX.mem_write;
  next_EXtoMEM.mem_to_reg = Reg_DEtoEX.mem_to_reg;
  next_EXtoMEM.alu_result = alu_result;
  next_EXtoMEM.rs2_val = Reg_DEtoEX.rs2_val;  // for sw
  next_EXtoMEM.rd = Reg_DEtoEX.rd;
  next_EXtoMEM.pc = Reg_DEtoEX.pc;
  next_EXtoMEM.valid = true;
  
  // branch resolution (blt)
  next_EXtoMEM.branch_taken = false;
  if (Reg_DEtoEX.branch) {
    // branch taken if alu_result == 1 (rs1 < rs2)
    if (alu_result == 1) {
      next_EXtoMEM.branch_taken = true;
      next_EXtoMEM.branch_target = Reg_DEtoEX.pc + Reg_DEtoEX.imm;
    }
  }
  
  Reg_EXtoMEM = next_EXtoMEM;
}

void pipe_stage_decode()
{
  // decode stage: extract instruction fields, read registers, generate control signals
  Pipe_Reg_DEtoEX next_DEtoEX;
  memset(&next_DEtoEX, 0, sizeof(Pipe_Reg_DEtoEX));
  
  // handle flush (branch misprediction)
  if (flush_DEEX) {
    next_DEtoEX.valid = false;
    Reg_DEtoEX = next_DEtoEX;
    flush_DEEX = false;
    return;
  }
  
  // handle stall (load-use hazard)
  if (stall_pipeline) {
    // insert bubble (nop)
    next_DEtoEX.valid = false;
    Reg_DEtoEX = next_DEtoEX;
    return;
  }
  
  if (!Reg_IFtoDE.valid) {
    // bubble, propagate invalid
    next_DEtoEX.valid = false;
    Reg_DEtoEX = next_DEtoEX;
    return;
  }
  
  uint32_t instr = Reg_IFtoDE.instr;
  
  // check for halt (all zeros)
  if (instr == 0x00000000) {
    next_DEtoEX.valid = false;
    Reg_DEtoEX = next_DEtoEX;
    RUN_BIT = 0;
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
      imm = (((instr >> 8) & 0xF) << 1) |
            (((instr >> 25) & 0x3F) << 5) |
            (((instr >> 7) & 0x1) << 11) |
            (((int32_t)instr >> 31) << 12);
      break;
    case 0x17:  // U-type (auipc)
      imm = (int32_t)(instr & 0xFFFFF000);
      break;
  }
  
  // read register file
  next_DEtoEX.rs1_val = CURRENT_STATE.REGS[rs1];
  next_DEtoEX.rs2_val = CURRENT_STATE.REGS[rs2];
  next_DEtoEX.imm = imm;
  next_DEtoEX.rd = rd;
  next_DEtoEX.rs1 = rs1;
  next_DEtoEX.rs2 = rs2;
  next_DEtoEX.pc = Reg_IFtoDE.pc;
  next_DEtoEX.valid = true;
  
  // generate control signals based on opcode
  switch (opcode) {
    case 0x33:  // R-type (add, sub)
      next_DEtoEX.reg_write = true;
      next_DEtoEX.alu_src = false;  // use rs2_val
      next_DEtoEX.mem_read = false;
      next_DEtoEX.mem_write = false;
      next_DEtoEX.mem_to_reg = false;
      next_DEtoEX.branch = false;
      next_DEtoEX.alu_op = (funct7 == 0x20) ? 1 : 0;  // sub or add
      break;
      
    case 0x13:  // I-type (addi)
      next_DEtoEX.reg_write = true;
      next_DEtoEX.alu_src = true;  // use immediate
      next_DEtoEX.mem_read = false;
      next_DEtoEX.mem_write = false;
      next_DEtoEX.mem_to_reg = false;
      next_DEtoEX.branch = false;
      next_DEtoEX.alu_op = 0;  // add
      break;
      
    case 0x03:  // lw
      next_DEtoEX.reg_write = true;
      next_DEtoEX.alu_src = true;  // use immediate for address
      next_DEtoEX.mem_read = true;
      next_DEtoEX.mem_write = false;
      next_DEtoEX.mem_to_reg = true;  // write memory data to register
      next_DEtoEX.branch = false;
      next_DEtoEX.alu_op = 0;  // add (address calculation)
      break;
      
    case 0x23:  // sw
      next_DEtoEX.reg_write = false;
      next_DEtoEX.alu_src = true;  // use immediate for address
      next_DEtoEX.mem_read = false;
      next_DEtoEX.mem_write = true;
      next_DEtoEX.mem_to_reg = false;
      next_DEtoEX.branch = false;
      next_DEtoEX.alu_op = 0;  // add (address calculation)
      break;
      
    case 0x63:  // blt
      next_DEtoEX.reg_write = false;
      next_DEtoEX.alu_src = false;  // compare rs1 and rs2
      next_DEtoEX.mem_read = false;
      next_DEtoEX.mem_write = false;
      next_DEtoEX.mem_to_reg = false;
      next_DEtoEX.branch = true;
      next_DEtoEX.alu_op = 2;  // comparison
      break;
      
    case 0x17:  // auipc
      next_DEtoEX.reg_write = true;
      next_DEtoEX.alu_src = true;  // use immediate
      next_DEtoEX.mem_read = false;
      next_DEtoEX.mem_write = false;
      next_DEtoEX.mem_to_reg = false;
      next_DEtoEX.branch = false;
      next_DEtoEX.alu_op = 3;  // auipc operation
      break;
  }
  
  // hazard detection: load-use hazard
  // if ID/EX is a load (mem_read) and its rd matches current rs1 or rs2, stall
  if (Reg_DEtoEX.valid && Reg_DEtoEX.mem_read) {
    if ((Reg_DEtoEX.rd == rs1 && rs1 != 0) || (Reg_DEtoEX.rd == rs2 && rs2 != 0)) {
      // stall for 1 cycle
      stall_pipeline = true;
      next_DEtoEX.valid = false;  // insert bubble
      Reg_DEtoEX = next_DEtoEX;
      return;
    }
  }
  
  stall_pipeline = false;  // no stall needed
  Reg_DEtoEX = next_DEtoEX;
}

void pipe_stage_fetch()
{
  // fetch stage: read instruction from memory
  Pipe_Reg_IFtoDE next_IFtoDE;
  memset(&next_IFtoDE, 0, sizeof(Pipe_Reg_IFtoDE));
  
  // handle flush (branch misprediction)
  if (flush_IFDE) {
    next_IFtoDE.valid = false;
    Reg_IFtoDE = next_IFtoDE;
    flush_IFDE = false;
    stat_inst_fetch--;  // don't count flushed fetch
    return;
  }
  
  // handle stall (load-use hazard)
  if (stall_pipeline) {
    // don't fetch new instruction, keep current PC
    return;  // Reg_IFtoDE unchanged
  }
  
  // fetch instruction from memory
  next_IFtoDE.instr = mem_read_32(CURRENT_STATE.PC);
  next_IFtoDE.pc = CURRENT_STATE.PC;
  next_IFtoDE.valid = true;
  
  // increment PC
  CURRENT_STATE.PC = CURRENT_STATE.PC + 4;
  
  // update statistics
  stat_inst_fetch++;
  
  Reg_IFtoDE = next_IFtoDE;
}