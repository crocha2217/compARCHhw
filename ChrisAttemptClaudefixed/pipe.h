#ifndef _PIPE_H_
#define _PIPE_H_

#include "shell.h"
#include "stdbool.h"
#include <limits.h>

#define RISCV_REGS 32
#define HALT_INSTRUCTION 0x00000000

typedef struct CPU_State_Struct {
  uint32_t PC;		/* program counter */
  int32_t REGS[RISCV_REGS]; /* register file. */
  int FLAG_NV;        /* invalid operation */
  int FLAG_DZ;        /* divide by zero */
  int FLAG_OF;        /* overflow */
  int FLAG_UF;        /* underflow */
  int FLAG_NX;        /* inexact */
} CPU_State;

// pipeline register between IF and DE stages
typedef struct Pipe_Reg_IFtoDE {
  uint32_t instr;        // fetched instruction
  uint32_t pc;           // PC of this instruction
  bool valid;            // is this a valid instruction (not bubble)
  bool halt;             // flag to indicate execution halt
} Pipe_Reg_IFtoDE;

// pipeline register between DE and EX stages
typedef struct Pipe_Reg_DEtoEX {
  // control signals
  bool reg_write;        // write to register file in WB
  bool mem_read;         // read from memory in MEM
  bool mem_write;        // write to memory in MEM
  bool mem_to_reg;       // select memory data for WB (vs ALU result)
  bool alu_src;          // select immediate (vs rs2_val) for ALU
  bool branch;           // is this a branch instruction
  uint8_t alu_op;        // ALU operation to perform
  
  // data values
  int32_t rs1_val;       // value of rs1 from register file
  int32_t rs2_val;       // value of rs2 from register file
  int32_t imm;           // sign-extended immediate
  
  // register indices
  uint8_t rd;            // destination register
  uint8_t rs1;           // source register 1 index
  uint8_t rs2;           // source register 2 index
  
  uint32_t pc;           // PC of this instruction
  bool valid;            // is this a valid instruction (not bubble)
  bool halt;             // flag to indicate execution halt
} Pipe_Reg_DEtoEX;


// pipeline register between EX and MEM stages
typedef struct Pipe_Reg_EXtoMEM {
  // control signals
  bool reg_write;        // write to register file in WB
  bool mem_read;         // read from memory
  bool mem_write;        // write to memory
  bool mem_to_reg;       // select memory data for WB
  bool branch_taken;     // was branch taken (resolved in EX)

  // data values
  int32_t alu_result;    // result from ALU
  int32_t rs2_val;       // value to store (for sw)
  uint32_t branch_target; // target PC if branch taken
  
  uint8_t rd;            // destination register
  uint32_t pc;           // PC of this instruction
  bool valid;            // is this a valid instruction (not bubble)
  bool halt;             // flag to indicate execution halt
} Pipe_Reg_EXtoMEM; 

// pipeline register between MEM and WB stages
typedef struct Pipe_Reg_MEMtoWB {
  // control signals
  bool reg_write;        // write to register file
  bool mem_to_reg;       // select memory data (vs ALU result)
  
  // data values
  int32_t mem_data;      // data read from memory
  int32_t alu_result;    // ALU result (if not using mem_data)
  
  uint8_t rd;            // destination register
  bool valid;            // is this a valid instruction (not bubble)
  bool halt;             // flag to indicate execution halt
} Pipe_Reg_MEMtoWB;


extern int RUN_BIT;

/* global variable -- pipeline state */
extern CPU_State CURRENT_STATE;

/* called during simulator startup */
void pipe_init();

/* this function calls the others */
void pipe_cycle();

/* each of these functions implements one stage of the pipeline */
void pipe_stage_fetch();
void pipe_stage_decode();
void pipe_stage_execute();
void pipe_stage_mem();
void pipe_stage_wb();

#endif
