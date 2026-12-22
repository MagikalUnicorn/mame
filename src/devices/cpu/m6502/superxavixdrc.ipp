// license:BSD-3-Clause
// copyright-holders:MagikalUnicorn
/***************************************************************************

    SuperXaviX dynamic recompiler.

    Compile short sequences in internal RAM when the bus can grant
    their accesses before the next peripheral event. The interpreter
    handles all other instructions and resumes interrupted accesses.

***************************************************************************/

#ifndef MAME_CPU_M6502_SUPERXAVIXDRC_IPP
#define MAME_CPU_M6502_SUPERXAVIXDRC_IPP

#pragma once

#include "cpu/drcumlsh.h"
#include "util/multibyte.h"

struct superxavix_device::drc_impl
{
	static constexpr u8 COMPILE_THRESHOLD = 8;
	static constexpr u32 MAX_BLOCKS = 1024;

	static constexpr u32 MAX_BYTES = 20;

	// A prefetched branch reads its displacement and the next opcode.
	// Each RAM access takes two clocks. A taken branch also has three idle clocks.
	static constexpr u8 BRANCH_ACCESSES = 2;
	static constexpr u8 TAKEN_BRANCH_CLOCKS = 2 * BRANCH_ACCESSES + 3;
	static constexpr u8 BRANCH_FLAGS[] = { F_N, F_V, F_C, F_Z };

	struct trace
	{
		uml::code_handle *entry = nullptr;
		u32 bytes = 0;
		u16 target = 0;
		u16 last_pc = 0;
		u8 *dest = nullptr;
		u8 length = 0;
		u8 cycles = 0;
		u8 accesses = 0;
		u8 hits = 0;
		u8 const *source = nullptr;
		u32 result = 0;
		u8 tail[MAX_BYTES - 4]{};
		bool absolute = false;
		u64 read_pages = 0;
		u64 write_pages = 0;
	};

	explicit drc_impl(superxavix_device &cpu) :
		m_cpu(cpu),
		m_uml(cpu, 8 * 1024 * 1024),
		m_ram(&cpu.m_drc_ram[0])
	{
		m_uml.initialize(0, 1, 8, 0, 4);
		m_uml.reset();
		// The SoC forwards instruction reads to the low bus. A program
		// tap invalidates that assumption. A low-bus tap requires a new
		// check of the direct RAM mapping before the next compiled block.
		m_program = cpu.space(AS_PROGRAM).add_change_notifier([this] (read_or_write mode)
		{
			if (mode != read_or_write::WRITE)
				m_direct_fetch_disabled = true;
		});
		m_lowbus = cpu.space(AS_LOW_BUS).add_change_notifier([this] (read_or_write mode)
		{
			// An opcode in progress may access RAM again before the next block.
			if (mode != read_or_write::WRITE)
				m_readable = 0;
			if (mode != read_or_write::READ)
				m_writable = 0;
			m_ram_mapping_dirty = true;
		});
	}

	static constexpr u64 page(u16 address) { return u64(1) << (address >> 8); }
	bool readable(u16 address) const { return m_readable & page(address); }
	bool writable(u16 address) const { return m_writable & page(address); }

	void check_ram()
	{
		m_ram_mapping_dirty = false;
		auto &lowbus = m_cpu.space(AS_LOW_BUS);
		// A handler on any byte excludes its page for that direction.
		// The sound descriptor write tap still permits direct reads.
		m_readable = m_writable = ~u64(0);
		for (u32 i = 0; i < 0x4000; ++i)
		{
			if (lowbus.get_write_ptr(i) != m_ram + i)
				m_writable &= ~page(i);
			if (lowbus.get_read_ptr(i) != m_ram + i)
				m_readable &= ~page(i);
		}
	}

	// A repeated load/branch pair is pure until the observed byte changes.
	// Counted branches change their register on every trip through the loop.
	u32 run_branch(trace &t)
	{
		if (t.source && t.result && u8(t.result) == *t.source)
			return BIT(t.result, 16) ? (t.result & 0x1ffff) | (m_limit << 17) : t.result;
		t.result = m_uml.execute(*t.entry);
		return t.result;
	}

	bool compile_branch(trace &t, u16 pc, u32 bytes)
	{
		u8 const opcode = bytes;
		u8 const arg = bytes >> 8;
		bool const load = opcode == 0xa4 || opcode == 0xa5 || opcode == 0xa6;
		bool const immediate = opcode == 0xa0 || opcode == 0xa2 || opcode == 0xa9;
		bool const counted = opcode == 0x88 || opcode == 0xca || opcode == 0xc2 || opcode == 0xc8 || opcode == 0xe8 || opcode == 0xe2;
		if ((!load && !immediate && !counted) || (load && arg >= 0xfe))
			return false;

		u8 const branch = bytes >> (counted ? 8 : 16);
		if (branch != 0xf0 && branch != 0xd0 && branch != 0x10 && branch != 0x30)
			return false;

		t.length = counted ? 3 : 4;
		t.target = pc + t.length + s8(bytes >> ((t.length - 1) * 8));
		if (t.target < 0x100 || t.target >= 0x4000 || m_compiled >= MAX_BLOCKS)
			return false;
		// Include both possible prefetches and the zero-page poll, if any.
		t.read_pages = page(pc) | page(pc + t.length) | page(t.target);
		if (load)
			t.read_pages |= page(arg);
		t.last_pc = pc + t.length - 2;
		// Only a zero-page load needs a read in addition to the code bytes.
		t.accesses = t.length + u8(load);
		t.cycles = 2 * (t.accesses - BRANCH_ACCESSES) + TAKEN_BRANCH_CLOCKS;
		if (!counted)
			t.source = load ? m_ram + arg : m_ram + pc + 1;
		switch (opcode)
		{
		case 0xa4: case 0xa0: case 0x88: case 0xc8: t.dest = &m_cpu.m_Y; break;
		case 0xa6: case 0xa2: case 0xca: case 0xe8: t.dest = &m_cpu.m_X; break;
		default: t.dest = &m_cpu.m_A; break;
		}

		// All memory is read-only during native execution. Return the proposed
		// result, NZ bits, branch decision and iteration count in one word.
		// Commit only after checking the bus can grant the complete interval.
		auto *const entry = m_uml.handle_alloc(util::string_format("sx_%04x_%u", pc, m_compiled).c_str());
		auto &block = m_uml.begin_block(48);
		UML_HANDLE(block, *entry);
		UML_LOAD(block, I1, &m_limit, 0, SIZE_DWORD, SCALE_x1);
		if (counted)
		{
			UML_LOAD(block, I0, t.dest, 0, SIZE_BYTE, SCALE_x1);
			UML_MOV(block, I2, 0);
			UML_LABEL(block, 1);
			UML_ADD(block, I2, I2, 1);
			if (opcode == 0x88 || opcode == 0xca || opcode == 0xc2)
				UML_SUB(block, I0, I0, 1);
			else
				UML_ADD(block, I0, I0, 1);
			UML_AND(block, I0, I0, 0xff);
		}
		else
		{
			if (load)
				UML_LOAD(block, I0, m_ram, arg, SIZE_BYTE, SCALE_x1);
			else
				UML_MOV(block, I0, arg);
			UML_MOV(block, I2, 1);
		}

		UML_TEST(block, I0, (branch & 0x80) ? 0xff : 0x80);
		bool const nonzero = branch == 0xd0 || branch == 0x30;
		UML_SETc(block, nonzero ? COND_NZ : COND_Z, I3);
		if (t.target == pc)
		{
			UML_TEST(block, I3, I3);
			if (counted)
			{
				UML_JMPc(block, COND_Z, 2);
				UML_CMP(block, I2, I1);
				UML_JMPc(block, COND_B, 1);
				UML_LABEL(block, 2);
			}
			else
			{
				// An unchanging RAM byte or immediate makes all iterations identical.
				UML_MOVc(block, COND_NZ, I2, I1);
			}
		}
		UML_SHL(block, I2, I2, 17);
		UML_SHL(block, I3, I3, 16);
		UML_OR(block, I2, I2, I3);
		UML_AND(block, I1, I0, 0x80);
		UML_TEST(block, I0, I0);
		UML_MOVc(block, COND_Z, I1, 2);
		UML_SHL(block, I1, I1, 8);
		UML_OR(block, I0, I0, I1);
		UML_OR(block, I0, I0, I2);
		UML_EXIT(block, I0);
		block.end();
		t.entry = entry;
		++m_compiled;
		return true;
	}

	enum class math_op { ASL, ASR, LSR, ROL, ROR, ADC, SBC, BIT_TEST, CMP_A, CMP_X, CMP_Y };
	static constexpr math_op SHIFT_OPS[] = { math_op::ASL, math_op::ROL, math_op::LSR, math_op::ROR };

	// I1 holds the updated status. Only the low byte of the result counts.
	void finish_nz(drcuml_block &block, uml::parameter result)
	{
		UML_AND(block, I2, result, F_N);
		UML_TEST(block, result, 0xff);
		UML_MOVc(block, COND_Z, I2, F_Z);
		UML_ROLINS(block, I1, I2, 0, F_N | F_Z);
		UML_STORE(block, &m_cpu.m_P, 0, I1, SIZE_BYTE, SCALE_x1);
	}

	void nz(drcuml_block &block, u8 &reg)
	{
		UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
		UML_LOAD(block, I1, &m_cpu.m_P, 0, SIZE_BYTE, SCALE_x1);
		finish_nz(block, uml::I0);
	}

	// I0 holds the zero-extended operand. XaviX keeps D in the status
	// register but both forms of ADC and SBC always use binary arithmetic.
	void arithmetic_operand(drcuml_block &block, math_op op)
	{
		UML_LOAD(block, I1, &m_cpu.m_P, 0, SIZE_BYTE, SCALE_x1);
		u8 const *const lhs = op == math_op::CMP_X ? &m_cpu.m_X : op == math_op::CMP_Y ? &m_cpu.m_Y : &m_cpu.m_A;
		UML_LOAD(block, I2, lhs, 0, SIZE_BYTE, SCALE_x1);
		switch (op)
		{
		case math_op::BIT_TEST:
			UML_ROLINS(block, I1, I0, 0, F_N | F_V);
			UML_TEST(block, I2, I0);
			UML_SETc(block, COND_Z, I2);
			UML_ROLINS(block, I1, I2, 1, F_Z);
			UML_STORE(block, &m_cpu.m_P, 0, I1, SIZE_BYTE, SCALE_x1);
			break;

		case math_op::CMP_A:
		case math_op::CMP_X:
		case math_op::CMP_Y:
			UML_SUB(block, I0, I2, I0);
			UML_SETc(block, COND_AE, I2);
			UML_ROLINS(block, I1, I2, 0, F_C);
			finish_nz(block, uml::I0);
			break;

		case math_op::ADC:
		case math_op::SBC:
			// A + ~operand + C gives SBC with carry set for no borrow.
			if (op == math_op::SBC)
				UML_XOR(block, I0, I0, 0xff);
			UML_CARRY(block, I1, 0);
			UML_ADDC(block, I3, I2, I0);
			UML_ROLINS(block, I1, I3, 32 - 8, F_C);
			// Overflow when the sign of the sum differs from both addends.
			UML_XOR(block, I0, I0, I3);
			UML_XOR(block, I2, I2, I3);
			UML_AND(block, I2, I2, I0);
			UML_ROLINS(block, I1, I2, 32 - 1, F_V);
			UML_STORE(block, &m_cpu.m_A, 0, I3, SIZE_BYTE, SCALE_x1);
			finish_nz(block, uml::I3);
			break;

		default:
			fatalerror("Invalid SuperXaviX arithmetic operand");
		}
	}

	void arithmetic(drcuml_block &block, math_op op, u16 &reg)
	{
		UML_LOAD(block, I0, &reg, 0, SIZE_WORD, SCALE_x1);
		UML_AND(block, I0, I0, 0xff);
		arithmetic_operand(block, op);
	}

	void arithmetic(drcuml_block &block, math_op op, u8 &reg)
	{
		UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
		switch (op)
		{
		case math_op::ASL:
		case math_op::ROL:
			UML_LOAD(block, I1, &m_cpu.m_P, 0, SIZE_BYTE, SCALE_x1);
			UML_SHL(block, I0, I0, 1);
			if (op == math_op::ROL)
				UML_ROLINS(block, I0, I1, 0, 1);
			UML_ROLINS(block, I1, I0, 32 - 8, F_C);
			break;

		case math_op::ASR:
		case math_op::LSR:
		case math_op::ROR:
			UML_LOAD(block, I1, &m_cpu.m_P, 0, SIZE_BYTE, SCALE_x1);
			if (op == math_op::ROR)
				UML_ROLINS(block, I0, I1, 8, 0x100);
			else if (op == math_op::ASR)
				UML_SEXT(block, I0, I0, SIZE_BYTE);
			UML_ROLINS(block, I1, I0, 0, F_C);
			UML_SHR(block, I0, I0, 1);
			break;

		default:
			arithmetic_operand(block, op);
			return;
		}
		UML_STORE(block, &reg, 0, I0, SIZE_BYTE, SCALE_x1);
		finish_nz(block, uml::I0);
	}

	void move(drcuml_block &block, u8 &dest, u8 &src, bool flags = true)
	{
		UML_LOAD(block, I0, &src, 0, SIZE_BYTE, SCALE_x1);
		UML_STORE(block, &dest, 0, I0, SIZE_BYTE, SCALE_x1);
		if (flags)
			nz(block, dest);
	}

	void modify(drcuml_block &block, u8 op, u8 &reg)
	{
		switch (op)
		{
		case 0x1a:
			arithmetic(block, math_op::ASR, reg);
			return;
		case 0x88: case 0xc2: case 0xca:
			UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
			UML_SUB(block, I0, I0, 1);
			break;
		case 0xc8: case 0xe2: case 0xe8:
			UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
			UML_ADD(block, I0, I0, 1);
			break;
		case 0xb2:
			UML_MOV(block, I0, 0);
			break;
		case 0xd2:
			UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
			UML_XOR(block, I0, I0, 0xff);
			break;
		case 0xf2:
			UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
			UML_SUB(block, I0, 0, I0);
			break;
		default:
			arithmetic(block, SHIFT_OPS[BIT(op, 5, 2)], reg);
			return;
		}
		UML_STORE(block, &reg, 0, I0, SIZE_BYTE, SCALE_x1);
		nz(block, reg);
	}

	template <typename T>
	void alu(drcuml_block &block, u8 op, T &src)
	{
		switch (op)
		{
		case 0x24: case 0x2c: case 0x3a:
			return arithmetic(block, math_op::BIT_TEST, src);
		case 0xc0: case 0xc4: case 0xcc:
			return arithmetic(block, math_op::CMP_Y, src);
		case 0xe0: case 0xe4: case 0xec:
			return arithmetic(block, math_op::CMP_X, src);
		}
		switch (op >> 5)
		{
		case 3: return arithmetic(block, math_op::ADC, src);
		case 5:
			switch (op)
			{
			case 0xa0: case 0xa4: case 0xac:
				return move(block, m_cpu.m_Y, m_cpu.m_operand);
			case 0xa2: case 0xa6: case 0xae:
				return move(block, m_cpu.m_X, m_cpu.m_operand);
			default:
				return move(block, m_cpu.m_A, m_cpu.m_operand);
			}
		case 6: return arithmetic(block, math_op::CMP_A, src);
		case 7: return arithmetic(block, math_op::SBC, src);
		}
		UML_LOAD(block, I0, &src, 0, sizeof(T) == 1 ? SIZE_BYTE : SIZE_WORD, SCALE_x1);
		UML_LOAD(block, I1, &m_cpu.m_A, 0, SIZE_BYTE, SCALE_x1);
		switch (op >> 5)
		{
		case 0: UML_OR(block, I0, I0, I1); break;
		case 1: UML_AND(block, I0, I0, I1); break;
		case 2: UML_XOR(block, I0, I0, I1); break;
		default: fatalerror("Unexpected SuperXaviX ALU opcode %02x", op);
		}
		UML_STORE(block, &m_cpu.m_A, 0, I0, SIZE_BYTE, SCALE_x1);
		nz(block, m_cpu.m_A);
	}

	void pointer(drcuml_block &block, u8 op)
	{
		auto &reg = BIT(op, 2) ? m_cpu.m_pb : m_cpu.m_pa;
		u32 const shift = (op >> 6) * 8;
		UML_LOAD(block, I0, &reg, 0, SIZE_DWORD, SCALE_x1);
		if (shift == 24)
		{
			if (BIT(op, 5))
				UML_ADD(block, I1, I0, 1);
			else
				UML_SUB(block, I1, I0, 1);
			UML_ROLINS(block, I0, I1, 0, 0xff);
			UML_STORE(block, &reg, 0, I0, SIZE_DWORD, SCALE_x1);
			UML_LOAD(block, I1, &m_cpu.m_P, 0, SIZE_BYTE, SCALE_x1);
			finish_nz(block, uml::I0);
		}
		else if (BIT(op, 5))
		{
			UML_SHR(block, I0, I0, shift);
			UML_STORE(block, &m_cpu.m_A, 0, I0, SIZE_BYTE, SCALE_x1);
			nz(block, m_cpu.m_A);
		}
		else
		{
			UML_LOAD(block, I1, &m_cpu.m_A, 0, SIZE_BYTE, SCALE_x1);
			UML_ROLINS(block, I0, I1, shift, 0xffU << shift);
			UML_AND(block, I0, I0, 0xffffff);
			UML_STORE(block, &reg, 0, I0, SIZE_DWORD, SCALE_x1);
		}
	}

	void flag(drcuml_block &block, u8 op, u8 mask)
	{
		UML_LOAD(block, I0, &m_cpu.m_P, 0, SIZE_BYTE, SCALE_x1);
		if (op == 0x02)
		{
			UML_AND(block, I1, I0, F_C);
			UML_XOR(block, I1, I1, 0xffff);
			UML_STORE(block, &m_cpu.m_TMP, 0, I1, SIZE_WORD, SCALE_x1);
			UML_XOR(block, I0, I0, F_C);
		}
		else if (op == 0x38 || op == 0x89 || op == 0xf8)
			UML_OR(block, I0, I0, mask);
		else
			UML_AND(block, I0, I0, 0xff ^ mask);
		UML_STORE(block, &m_cpu.m_P, 0, I0, SIZE_BYTE, SCALE_x1);
	}

	void emit_implied(drcuml_block &block, u8 op)
	{
		if ((op & 0x13) == 0x03)
		{
			u8 *const regs[] = { &m_cpu.m_j, &m_cpu.m_k, &m_cpu.m_l, &m_cpu.m_m };
			u8 &reg = *regs[BIT(op, 2, 2)];
			if ((op >> 5) == 4)
				move(block, reg, m_cpu.m_A, false);
			else if ((op >> 5) == 5)
				move(block, m_cpu.m_A, reg);
			else
				alu(block, op, reg);
			return;
		}
		if ((op & 0x1b) == 0x1b)
			return pointer(block, op);

		switch (op)
		{
		case 0x0a: case 0x1a: case 0x2a: case 0x4a: case 0x6a:
		case 0xb2: case 0xc2: case 0xd2: case 0xe2: case 0xf2:
			modify(block, op, m_cpu.m_A);
			break;
		case 0x88: case 0xc8: modify(block, op, m_cpu.m_Y); break;
		case 0xca: case 0xe8: modify(block, op, m_cpu.m_X); break;
		case 0x8a: move(block, m_cpu.m_A, m_cpu.m_X); break;
		case 0x98: move(block, m_cpu.m_A, m_cpu.m_Y); break;
		case 0xa8: move(block, m_cpu.m_Y, m_cpu.m_A); break;
		case 0xaa: move(block, m_cpu.m_X, m_cpu.m_A); break;
		case 0x9a:
			UML_LOAD(block, I0, &m_cpu.m_SP, 0, SIZE_WORD, SCALE_x1);
			UML_LOAD(block, I1, &m_cpu.m_X, 0, SIZE_BYTE, SCALE_x1);
			UML_ROLINS(block, I0, I1, 0, 0xff);
			UML_STORE(block, &m_cpu.m_SP, 0, I0, SIZE_WORD, SCALE_x1);
			break;
		case 0xba:
			UML_LOAD(block, I0, &m_cpu.m_SP, 0, SIZE_WORD, SCALE_x1);
			UML_STORE(block, &m_cpu.m_X, 0, I0, SIZE_BYTE, SCALE_x1);
			nz(block, m_cpu.m_X);
			break;
		case 0x02: case 0x18: case 0x38: flag(block, op, F_C); break;
		case 0x89: case 0xb8: flag(block, op, F_V); break;
		case 0xd8: case 0xf8: flag(block, op, F_D); break;
		case 0xea: break;
		default: fatalerror("Unexpected SuperXaviX implied opcode %02x", op);
		}
	}

	// Only fixed-address operations with known bus costs can share a grant.
	// An instruction that changes interrupt masking or accesses I/O ends the run.
	enum class form { END, IMPLIED, IMMEDIATE, ZERO_PAGE, ABSOLUTE, JUMP };

	static form decode(u8 op)
	{
		if ((op & 0x13) == 0x03 || (op & 0x1b) == 0x1b)
			return form::IMPLIED;

		switch (op)
		{
		case 0x02: case 0x0a: case 0x18: case 0x1a: case 0x2a: case 0x38:
		case 0x4a: case 0x6a: case 0x88: case 0x89: case 0x8a: case 0x98:
		case 0x9a: case 0xa8: case 0xaa: case 0xb2: case 0xb8: case 0xba:
		case 0xc2: case 0xc8: case 0xca: case 0xd2: case 0xd8: case 0xe2:
		case 0xe8: case 0xea: case 0xf2: case 0xf8:
			return form::IMPLIED;
		case 0x09: case 0x29: case 0x3a: case 0x49: case 0x69: case 0xa0:
		case 0xa2: case 0xa9: case 0xc0: case 0xc9: case 0xe0: case 0xe9:
			return form::IMMEDIATE;
		case 0x05: case 0x24: case 0x25: case 0x45: case 0x65: case 0x82:
		case 0x84: case 0x85: case 0x86: case 0xa4: case 0xa5: case 0xa6:
		case 0xc4: case 0xc5: case 0xe4: case 0xe5:
			return form::ZERO_PAGE;
		case 0x0d: case 0x2c: case 0x2d: case 0x4d: case 0x6d: case 0x8c:
		case 0x8d: case 0x8e: case 0x92: case 0xac: case 0xad: case 0xae:
		case 0xcc: case 0xcd: case 0xec: case 0xed:
			return form::ABSOLUTE;
		case 0x4c:
			return form::JUMP;
		default:
			return form::END;
		}
	}

	void emit_direct(drcuml_block &block, u8 op, form mode, u16 arg)
	{
		if (mode == form::IMPLIED)
			return emit_implied(block, op);

		bool const load = (op >> 5) == 5;
		if (mode == form::IMMEDIATE && load)
		{
			UML_STORE(block, &m_cpu.m_operand, 0, arg, SIZE_BYTE, SCALE_x1);
			return alu(block, op, m_cpu.m_operand);
		}

		UML_STORE(block, &m_cpu.m_TMP, 0, arg, SIZE_WORD, SCALE_x1);
		if (mode == form::IMMEDIATE)
			return alu(block, op, m_cpu.m_TMP);
		if (mode == form::JUMP)
			return;

		if ((op >> 5) == 4)
		{
			if (op == 0x82 || op == 0x92)
			{
				UML_STORE(block, m_ram, arg, 0, SIZE_BYTE, SCALE_x1);
			}
			else
			{
				u8 &reg = BIT(op, 0) ? m_cpu.m_A : BIT(op, 1) ? m_cpu.m_X : m_cpu.m_Y;
				UML_LOAD(block, I0, &reg, 0, SIZE_BYTE, SCALE_x1);
				UML_STORE(block, m_ram, arg, I0, SIZE_BYTE, SCALE_x1);
			}
		}
		else
		{
			u8 &latch = (load || (mode == form::ZERO_PAGE && op < 0x60)) ? m_cpu.m_operand : m_cpu.m_TMP2;
			UML_LOAD(block, I0, m_ram, arg, SIZE_BYTE, SCALE_x1);
			UML_STORE(block, &latch, 0, I0, SIZE_BYTE, SCALE_x1);
			alu(block, op, latch);
		}
	}

	bool compile_sequence(trace &t, u16 pc)
	{
		if (m_compiled >= MAX_BLOCKS)
			return false;
		struct step { u8 op; form mode; u16 arg; };
		step steps[10];
		u32 count = 0;
		u32 const end = std::min<u32>(pc + MAX_BYTES, 0x3fff);
		u32 next = pc;
		while (count < std::size(steps) && next < end)
		{
			u8 const op = m_ram[next];
			form const mode = decode(op);
			u32 const size = mode == form::IMPLIED ? 1 : (mode == form::ABSOLUTE || mode == form::JUMP) ? 3 : 2;
			if (mode == form::END || next + size > end)
				break;

			u16 const arg = size == 1 ? 0 : size == 2 ? m_ram[next + 1] : get_u16le(m_ram + next + 1);
			if (mode == form::ZERO_PAGE || mode == form::ABSOLUTE)
			{
				bool const write = (op >> 5) == 4;
				// Stop before a tapped store or one that may overwrite this code.
				if (arg >= 0x4000 || arg == 0xfe || arg == 0xff)
					break;
				if (write && (!BIT(m_writable, arg >> 8) || (arg >= pc && arg <= end)))
					break;
				t.absolute |= mode == form::ABSOLUTE;
				if (write)
					t.write_pages |= page(arg);
				else
					t.read_pages |= page(arg);
				++t.accesses;
			}
			if (mode == form::JUMP && (arg < 0x100 || arg >= 0x4000))
				break;
			steps[count++] = { op, mode, arg };
			t.last_pc = next;
			t.accesses += size;
			next += size;
			if (mode == form::JUMP)
				break;
		}
		if (count < 2)
			return false;
		t.length = next - pc;
		if (t.length > 4)
			std::copy_n(m_ram + pc + 4, t.length - 4, t.tail);
		t.target = steps[count - 1].mode == form::JUMP ? steps[count - 1].arg : next;
		// A block spans at most two code pages. A jump can prefetch a third.
		t.read_pages |= page(pc) | page(next - 1) | page(t.target);
		t.cycles = 2 * t.accesses;
		auto *const entry = m_uml.handle_alloc(util::string_format("sx_ram_%04x_%u", pc, m_compiled).c_str());
		auto &block = m_uml.begin_block(32 * count + 2);
		UML_HANDLE(block, *entry);
		for (u32 i = 0; i < count; ++i)
			emit_direct(block, steps[i].op, steps[i].mode, steps[i].arg);
		UML_EXIT(block, 0);
		block.end();
		t.entry = entry;
		++m_compiled;
		return true;
	}

	superxavix_device &m_cpu;
	drcuml_state m_uml;
	util::notifier_subscription m_program, m_lowbus;
	trace m_traces[0x4000]{};
	u8 *const m_ram;
	u64 m_readable = 0;
	u64 m_writable = 0;
	bool m_ram_mapping_dirty = true;
	bool m_direct_fetch_disabled = false;
	u32 m_limit = 0;
	u32 m_compiled = 0;
};

void superxavix_device::start_drc()
{
	if (allow_drc() && !debugger_enabled() && m_drc_ram && m_drc_ram.bytes() == 0x4000 && !m_internal_block_grant_cb.isnull())
		m_drc = std::make_unique<drc_impl>(*this);
}

bool superxavix_device::execute_block()
{
	if (m_NPC < 0x100 || m_NPC >= 0x3ffc || m_codebank >= 0x80 || m_icount <= 4
			|| m_inst_state != m_IR || m_PC != m_NPC + 1 || m_inst_substate || m_sync
			|| m_irq_state || m_apu_irq_state || m_irq_sampled || m_irq_taken || m_nmi_sampled || m_nmi_pending || m_inhibit_interrupts
			|| !m_rdy_state || !m_sync_w.isunset()
			|| m_bus_kind != access_kind::NONE || m_access_kind != access_kind::NONE || m_data_lanes || m_data_valid)
		return false;
	auto &drc = *m_drc;
	if (drc.m_direct_fetch_disabled)
		return false;
	if (drc.m_ram_mapping_dirty)
		drc.check_ram();

	u64 const now = m_clock_end - m_icount;
	// Leave a clock in the slice to finish the next opcode fetch.
	u64 const deadline = std::min(m_next_event, m_clock_end - 1);
	auto const finish = [this, &drc] (u32 clocks, u16 final_pc, u16 next)
	{
		sample_interrupt();
		m_PPC = final_pc;
		m_inst_state = drc.m_ram[final_pc];
		m_NPC = next;
		m_PC = m_NPC + 1;
		m_IR = drc.m_ram[m_NPC];
		m_access_address = code_address(m_NPC);
		m_access_data = 0;
		m_access_started = true;
		m_icount -= clocks;
		m_access_cycle = m_cycle_end - m_icount - 1;
		return true;
	};

	if ((m_IR & 0x1f) == 0x10)
	{
		// A branch can complete directly when its idle cycles fit before the next event.
		bool const set = bool(m_P & drc_impl::BRANCH_FLAGS[m_IR >> 6]);
		bool const taken = set == BIT(m_IR, 5);
		u32 const clocks = drc_impl::TAKEN_BRANCH_CLOCKS - (taken ? 0 : 1);
		if (deadline < now + clocks || !drc.readable(m_NPC) || !drc.readable(m_NPC + 1) || drc.m_ram[m_NPC] != m_IR)
			return false;

		u8 const displacement = drc.m_ram[m_NPC + 1];
		u16 const next = m_NPC + 2 + (taken ? s8(displacement) : 0);
		if (next < 0x100 || next >= 0x4000 || !drc.readable(next) || !m_internal_block_grant_cb(drc_impl::BRANCH_ACCESSES, clocks))
			return false;

		m_TMP = displacement;
		return finish(clocks, m_NPC, next);
	}

	u32 const bytes = get_u32le(drc.m_ram + m_NPC);
	if (u8(bytes) != m_IR)
		return false;
	auto &t = drc.m_traces[m_NPC];
	// A DMA transfer or a state load can also change a compiled operand.
	if (t.bytes != bytes || (t.length > 4 && std::memcmp(t.tail, drc.m_ram + m_NPC + 4, t.length - 4)))
	{
		t = {};
		t.bytes = bytes;
	}
	if (!t.entry)
	{
		// Compile frequently visited code and stop retrying unsupported sequences.
		if (t.hits == drc_impl::COMPILE_THRESHOLD)
			return false;
		if (++t.hits < drc_impl::COMPILE_THRESHOLD)
			return false;
		try
		{
			if (!drc.compile_branch(t, m_NPC, bytes) && !drc.compile_sequence(t, m_NPC))
				return false;
		}
		catch (drcuml_block::abort_compilation const &)
		{
			m_drc.reset();
			return false;
		}
	}

	// Recheck cached blocks before reading a poll source or reserving cycles.
	if (t.read_pages & ~drc.m_readable)
		return false;

	u32 clocks = t.cycles;
	u16 next = t.target;
	u16 final_pc = t.last_pc;
	if (deadline < now + clocks)
	{
		// A device event may separate a load from its conditional branch.
		// Keep the branch prefetched for the normal resumable dispatch.
		if (!t.source)
			return false;
		clocks -= drc_impl::TAKEN_BRANCH_CLOCKS;
		if (deadline < now + clocks || !m_internal_block_grant_cb(t.accesses - drc_impl::BRANCH_ACCESSES, clocks))
			return false;
		if (t.accesses > t.length)
			m_TMP = u8(bytes >> 8);
		m_operand = *t.source;
		*t.dest = m_operand;
		m_P = (m_P & ~(F_N | F_Z)) | (m_operand & F_N) | (m_operand ? 0 : F_Z);
		next = t.last_pc;
		final_pc = m_NPC;
	}
	else if (t.dest)
	{
		drc.m_limit = t.target == m_NPC ? std::min<u64>((deadline - now) / clocks, 0x3fff) : 1;
		u32 const result = drc.run_branch(t);
		bool const taken = BIT(result, 16);
		u32 const count = result >> 17;
		u32 accesses = t.accesses * count;
		clocks = clocks * count - (taken ? 0 : 1);

		// Two RAM polls can branch back to one another. Neither load
		// writes RAM or depends on the other register. If both branches are
		// taken, repeat the pair only up to the next possible bus event.
		auto const *last = &t;
		u32 final = result;
		if (taken && t.source && next != m_NPC && next < 0x3ffc)
		{
			auto &other = drc.m_traces[next];
			if (other.entry && other.source && other.target == m_NPC
					&& !(other.read_pages & ~drc.m_readable)
					&& deadline >= now + clocks + other.cycles && get_u32le(drc.m_ram + next) == other.bytes)
			{
				u32 const second = drc.run_branch(other);
				if (BIT(second, 16))
				{
					clocks += other.cycles;
					u32 const repeats = (deadline - now) / clocks;
					clocks *= repeats;
					accesses = (accesses + other.accesses) * repeats;
					next = m_NPC;
					last = &other;
					final = second;
				}
			}
		}

		if (!m_internal_block_grant_cb(accesses, clocks))
			return false;
		*t.dest = u8(result);
		if (last != &t)
			*last->dest = u8(final);
		m_P = (m_P & ~(F_N | F_Z)) | u8(final >> 8);
		if (t.source)
			m_operand = u8(final);
		m_TMP = drc.m_ram[last->last_pc + 1];
		if (!taken)
			next = t.last_pc + 2;
		final_pc = last->last_pc;
	}
	else
	{
		// The straight-line block writes registers directly, so reserve
		// its complete interval before entering the generated code.
		if ((t.write_pages & ~drc.m_writable) || (t.absolute && m_databank >= 0x80))
			return false;
		if (!m_internal_block_grant_cb(t.accesses, clocks))
			return false;
		drc.m_uml.execute(*t.entry);
	}
	return finish(clocks, final_pc, next);
}

#endif // MAME_CPU_M6502_SUPERXAVIXDRC_IPP
