#!/usr/bin/env python3
"""
Apply three small patches to rysana-os/ftlc (tested on v0.5.2 and v0.5.3):
  1. Fix src/plugin/view.cpp so `.derive` sees parameters of inline class methods (`f->lazy->params`).
  2. Add Linux x86-64 `-shared` ELF `.so` output (SysV DT_HASH + .dynsym + .dynstr, no DF_1_PIE, no _start).
  3. Make `-shared` safe under multi-threaded host processes (.NET / glibc / musl):
     - Demote `__thread` globals to RIP-relative `.bss`/`.data` under `-shared` (never touch host `%fs:` TCB)
     - Skip `rtmemo` precompiled executable runtime blobs under `-shared`
     - Guard FTLC's built-in `malloc.c` allocator entry points with a deadlock-free spinlock (`__ftl_spin_lock`)

Usage:
  python3 patches/apply_ftlc_patches.py /path/to/ftlc
"""
import sys
from pathlib import Path

root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(".")

def patch(rel: str, old: str, new: str):
    p = root / rel
    s = p.read_text()
    if new in s:
        print(f"already patched: {rel}")
        return
    assert old in s, f"pattern not found in {rel}:\n{old}"
    assert s.count(old) == 1, f"pattern matched multiple times in {rel}"
    p.write_text(s.replace(old, new, 1))
    print(f"patched: {rel}")

# 0. src/plugin/view.cpp: preserve inline method parameters from f->lazy->params during .derive
patch(
    "src/plugin/view.cpp",
    "        for (usize k = f->hidden; k < f->params.size(); ++k) {\n            const Var* v = f->params[k];",
    "        const auto& fps = !f->params.empty() ? f->params : (f->lazy ? f->lazy->params : f->params);\n        for (usize k = f->hidden; k < fps.size(); ++k) {\n            const Var* v = fps[k];",
)

# 1. src/ir/ir.h: add `shared` flag & `shared_exports` list to IR::Module
patch(
    "src/ir/ir.h",
    "    bool reactor = false;\n",
    "    bool reactor = false;\n    bool shared = false;\n    Vec<Function*> shared_exports;\n",
)

# 2. src/ir/lower.cpp: collect defined non-runtime extern "C" user functions for -shared
patch(
    "src/ir/lower.cpp",
    """#if !defined(FTL_OS_LINUX)
        lower_host_names(prog, mod,
                         [](const Func* f) { return f->lower_node ? LowerShared::node_of(f).irf : nullptr; });
#endif""",
    """#if !defined(FTL_OS_LINUX)
        lower_host_names(prog, mod,
                         [](const Func* f) { return f->lower_node ? LowerShared::node_of(f).irf : nullptr; });
#endif
        for (const Func* f : prog.funcs)
            if (!f->runtime && (f->extern_c || f->c_linkage) && !f->is_static && f->body && f->lower_node)
                if (Function* irf = LowerShared::node_of(f).irf) mod.shared_exports.push_back(irf);""",
)

# 3. src/ir/inline.cpp: keep all shared_exports reachable
patch(
    "src/ir/inline.cpp",
    "    for (const auto& [w, name] : m.host_exports) visit(w);\n",
    "    for (const auto& [w, name] : m.host_exports) visit(w);\n    if (m.shared)\n        for (Function* w : m.shared_exports) visit(w);\n",
)

# 4. src/ir/pipeline.cpp: preserve strict SysV AMD64 ABI on exported functions when m.shared
patch(
    "src/ir/pipeline.cpp",
    """    if (level >= 2) propagate_constant_arguments(m);
    pass_in_registers(m);
    if constexpr (target_has_two_word_return) return_in_registers(m);""",
    """    if (!m.shared) {
        if (level >= 2) propagate_constant_arguments(m);
        pass_in_registers(m);
        if constexpr (target_has_two_word_return) return_in_registers(m);
    }""",
)

# 5. src/backend/backend.h: add `shared` to CodegenOptions and LinkImage
patch(
    "src/backend/backend.h",
    "    bool pie = false;\n    u64 isa = 0;\n",
    "    bool pie = false;\n    bool shared = false;\n    u64 isa = 0;\n",
)
patch(
    "src/backend/backend.h",
    "    bool pie = false;\n    const char* input = nullptr;\n",
    "    bool pie = false;\n    bool shared = false;\n    const char* input = nullptr;\n",
)

# 6. src/arch/x64/codegen.cpp: plumb shared, skip _start and self-relocate stub for -shared
patch(
    "src/arch/x64/codegen.cpp",
    "    s_->img.link.pie = opts_.pie;\n",
    "    s_->img.link.pie = opts_.pie;\n    s_->img.link.shared = opts_.shared;\n",
)
patch(
    "src/arch/x64/codegen.cpp",
    "    emit_start(img, m, opts_.stack_protector != 0);\n",
    "    if (!opts_.shared) emit_start(img, m, opts_.stack_protector != 0);\n",
)
patch(
    "src/arch/x64/codegen.cpp",
    "    if (img.link.pie) emit_relocate(img);\n",
    "    if (img.link.pie && !opts_.shared) emit_relocate(img);\n",
)
patch(
    "src/arch/x64/codegen.cpp",
    "    if (!fm || !(fm->image || !fm->record.empty() || all) || opts_.debug || opts_.symbols || (!f.c_runtime && !all) || f.profiled\n",
    "    if (!fm || !(fm->image || !fm->record.empty() || all) || opts_.debug || opts_.symbols || opts_.shared || (!f.c_runtime && !all) || f.profiled\n",
)

# 7. src/driver/main.cpp: accept -shared, set pie+reactor+shared, clear prog.main, pass through
patch(
    "src/driver/main.cpp",
    "    bool pie = false;\n};\n",
    "    bool pie = false;\n    bool shared = false;\n};\n",
)
patch(
    "src/driver/main.cpp",
    """                if (flag == "-shared" || flag == "--shared" || flag == "-Bshareable")
                    option_error("'%s': FTLC does not support shared libraries (it writes static executables)", a.c_str());""",
    """                if (flag == "-shared" || flag == "--shared" || flag == "-Bshareable")
                    o.link.shared = true, o.link.pie = true, o.reactor = true;""",
)
patch(
    "src/driver/main.cpp",
    """        else if (a == "-shared")
            option_error("'%s': FTLC does not support shared libraries (it writes static executables)",
                         a.c_str());""",
    """        else if (a == "-shared")
            o.link.shared = true, o.link.pie = true, o.reactor = true;""",
)
patch(
    "src/driver/main.cpp",
    "    if (!prog.main && !opt.assembly && !opt.reactor) fatal(\"undefined reference to 'main'\");\n",
    "    if (opt.link.shared) prog.main = nullptr;\n    if (!prog.main && !opt.assembly && !opt.reactor && !opt.link.shared) fatal(\"undefined reference to 'main'\");\n",
)
patch(
    "src/driver/main.cpp",
    "    mod.reactor = opt.reactor;\n",
    "    mod.reactor = opt.reactor;\n    mod.shared = opt.link.shared;\n    if (mod.shared)\n        for (auto& gl : mod.globals) gl.tls = false;\n",
)
patch(
    "src/driver/main.cpp",
    "    co.pie = opt.link.pie;\n",
    "    co.pie = opt.link.pie;\n    co.shared = opt.link.shared;\n",
)
patch(
    "src/driver/main.cpp",
    """    if (Ftl::target_is_x64 && !opt.emit_ir && !inline_notes && !facts && opt.pgo == Options::Pgo::None && !co.debug
        && !co.symbols && !debug_env().syms) {""",
    """    if (Ftl::target_is_x64 && !opt.emit_ir && !inline_notes && !facts && opt.pgo == Options::Pgo::None && !co.debug
        && !co.symbols && !co.shared && !debug_env().syms) {""",
)

# 8. src/os/linux/elf.cpp: emit real SysV DT_HASH + .dynsym + .dynstr + PT_DYNAMIC (without DF_1_PIE) for -shared
patch(
    "src/os/linux/elf.cpp",
    """    const u64 image_base = img.pie ? 0 : fixed_image_base;
    const StartFixups need = start_fixups(img, m);
    const u16 headers = u16(4 + img.pie + need.relocates() + 2 * need.relro);""",
    """    const u64 image_base = img.pie ? 0 : fixed_image_base;
    const StartFixups need = start_fixups(img, m);
    const bool has_dynamic = need.relocates() || img.shared;
    const u16 headers = u16(4 + (img.pie && !img.shared) + has_dynamic + 2 * need.relro);""",
)

patch(
    "src/os/linux/elf.cpp",
    """    Relative relative;
    u64 relr_addr = 0, rela_addr = 0, dynamic_addr = 0;
    usize dynamic_size = 0;
    if (need.relocates()) {
        Vec<u64> at;
        for (usize i = 0; i < m.globals.size(); ++i) {
            const auto& g = m.globals[i];
            if (g.zero || !glob_live[i]) continue;
            for (auto& r : g.relocs) {
                at.push_back(glob_addr[i] + r.offset);
                if (g.tls) at.push_back(at.back() + tls_init + 64);
            }
            if (tls_info(g)) at.push_back(glob_addr[i]), at.push_back(glob_addr[i] + 16);
        }
        relative = encode_relative(std::move(at));
        align_data(8);
        relr_addr = data_addr + data.size(), rela_addr = relr_addr + 8 * relative.relr.size();
        dynamic_addr = rela_addr + 24 * relative.rela.size() + (syms ? 48 : 40);
        dynamic_size = 16 * (relative.rela.empty() ? 11 : 14);
        data.resize(data.size() + (dynamic_addr + dynamic_size - relr_addr), 0);
    }""",
    """    Relative relative;
    u64 relr_addr = 0, rela_addr = 0, dynamic_addr = 0;
    u64 dyn_hash_addr = 0, dyn_sym_addr = 0, dyn_str_addr = 0;
    usize dynamic_size = 0;
    Vec<Function*> shared_syms;
    String shared_dynstr(1, '\\0');
    Vec<u32> shared_name_off, shared_hash;
    if (img.shared) {
        UnorderedMap<StringView, bool> seen;
        for (Function* f : m.shared_exports)
            if (f && f->text_pos >= 0 && seen.emplace(f->name, true).second) shared_syms.push_back(f);
        for (Function* f : shared_syms) {
            shared_name_off.push_back(u32(shared_dynstr.size()));
            shared_dynstr += f->name;
            shared_dynstr += '\\0';
        }
        auto elf_hash = [](StringView name) -> u32 {
            u32 h = 0;
            for (u8 c : name) {
                h = (h << 4) + c;
                if (u32 g = h & 0xf0000000u) h ^= g >> 24;
                h &= ~0xf0000000u;
            }
            return h;
        };
        u32 nbucket = u32(max<usize>(1, shared_syms.size()));
        u32 nchain = u32(shared_syms.size() + 1);
        shared_hash.assign(2 + nbucket + nchain, 0);
        shared_hash[0] = nbucket, shared_hash[1] = nchain;
        for (u32 idx = 0; idx < shared_syms.size(); ++idx) {
            u32 sym_idx = idx + 1;
            u32 b = elf_hash(shared_syms[idx]->name) % nbucket;
            shared_hash[2 + nbucket + sym_idx] = shared_hash[2 + b];
            shared_hash[2 + b] = sym_idx;
        }
    }
    if (has_dynamic) {
        if (need.relocates()) {
            Vec<u64> at;
            for (usize i = 0; i < m.globals.size(); ++i) {
                const auto& g = m.globals[i];
                if (g.zero || !glob_live[i]) continue;
                for (auto& r : g.relocs) {
                    at.push_back(glob_addr[i] + r.offset);
                    if (g.tls) at.push_back(at.back() + tls_init + 64);
                }
                if (tls_info(g)) at.push_back(glob_addr[i]), at.push_back(glob_addr[i] + 16);
            }
            relative = encode_relative(std::move(at));
        }
        align_data(8);
        relr_addr = data_addr + data.size();
        rela_addr = relr_addr + 8 * relative.relr.size();
        if (img.shared) {
            usize hash_bytes = (shared_hash.size() * 4 + 7) & ~usize(7);
            usize sym_bytes = (shared_syms.size() + 1) * 24;
            usize str_bytes = (shared_dynstr.size() + 7) & ~usize(7);
            dyn_hash_addr = rela_addr + 24 * relative.rela.size();
            dyn_sym_addr = dyn_hash_addr + hash_bytes;
            dyn_str_addr = dyn_sym_addr + sym_bytes;
            dynamic_addr = dyn_str_addr + str_bytes;
            usize entries = 5 + (!relative.relr.empty() ? 3 : 0) + (!relative.rela.empty() ? 3 : 0) + 3;
            dynamic_size = 16 * entries;
        } else {
            dynamic_addr = rela_addr + 24 * relative.rela.size() + (syms ? 48 : 40);
            dynamic_size = 16 * (relative.rela.empty() ? 11 : 14);
        }
        data.resize(data.size() + (dynamic_addr + dynamic_size - relr_addr), 0);
    }""",
)

patch(
    "src/os/linux/elf.cpp",
    """    if (need.relocates()) {
        auto put = [&, to = image_at(relr_addr)](auto... v) mutable { ((std::memcpy(to, &v, 8), to += 8), ...); };
        for (u64 v : relative.relr) put(v);
        for (u64 at : relative.rela) {
            u64 v;
            std::memcpy(&v, image_at(at), 8);
            put(at, u64{arch_info.arch == Arch::A64 ? 1027u : 8u}, v);
        }
        u64 no_symbols = rela_addr + 24 * relative.rela.size();
        put(u64{1} << 32 | 1, u64{0}, u64{0}, u64{0}, u64{0});
        if (syms) put(u64{0});
        constexpr u64 dt_hash = 4, dt_strtab = 5, dt_symtab = 6, dt_strsz = 10, dt_syment = 11;
        put(dt_hash, no_symbols, dt_symtab, no_symbols + 16, dt_syment, u64{24}, dt_strtab, syms ? dynamic_addr - 8 : no_symbols + 16, dt_strsz, u64{1});
        constexpr u64 dt_rela = 7, dt_flags = 30, dt_relrsz = 35, dt_relr = 36, dt_relrent = 37, dt_flags_1 = 0x6ffffffb;
        put(dt_relr, relr_addr, dt_relrsz, u64{8 * relative.relr.size()}, dt_relrent, u64{8});
        if (!relative.rela.empty()) put(dt_rela, rela_addr, dt_rela + 1, u64{24 * relative.rela.size()}, dt_rela + 2, u64{24});
        put(dt_flags, u64{8}, dt_flags_1, u64{0x08000001}, u64{0}, u64{0});
    }""",
    """    if (has_dynamic) {
        auto put = [&, to = image_at(relr_addr)](auto... v) mutable { ((std::memcpy(to, &v, 8), to += 8), ...); };
        for (u64 v : relative.relr) put(v);
        for (u64 at : relative.rela) {
            u64 v;
            std::memcpy(&v, image_at(at), 8);
            put(at, u64{arch_info.arch == Arch::A64 ? 1027u : 8u}, v);
        }
        constexpr u64 dt_hash = 4, dt_strtab = 5, dt_symtab = 6, dt_strsz = 10, dt_syment = 11;
        constexpr u64 dt_rela = 7, dt_flags = 30, dt_relrsz = 35, dt_relr = 36, dt_relrent = 37, dt_flags_1 = 0x6ffffffb;
        if (img.shared) {
            std::memcpy(image_at(dyn_hash_addr), shared_hash.data(), shared_hash.size() * 4);
            u8* sp = image_at(dyn_sym_addr) + 24;
            for (usize k = 0; k < shared_syms.size(); ++k) {
                u32 nm = shared_name_off[k];
                u8 info = 0x12, other = 0;
                u16 shndx = 1;
                u64 val = text_off + u64(shared_syms[k]->text_pos);
                u64 sz = 0;
                std::memcpy(sp, &nm, 4);
                sp[4] = info, sp[5] = other;
                std::memcpy(sp + 6, &shndx, 2);
                std::memcpy(sp + 8, &val, 8);
                std::memcpy(sp + 16, &sz, 8);
                sp += 24;
            }
            std::memcpy(image_at(dyn_str_addr), shared_dynstr.data(), shared_dynstr.size());
            auto dput = [&, to = image_at(dynamic_addr)](auto... v) mutable { ((std::memcpy(to, &v, 8), to += 8), ...); };
            dput(dt_hash, dyn_hash_addr, dt_symtab, dyn_sym_addr, dt_syment, u64{24},
                 dt_strtab, dyn_str_addr, dt_strsz, u64{shared_dynstr.size()});
            if (!relative.relr.empty())
                dput(dt_relr, relr_addr, dt_relrsz, u64{8 * relative.relr.size()}, dt_relrent, u64{8});
            if (!relative.rela.empty())
                dput(dt_rela, rela_addr, dt_rela + 1, u64{24 * relative.rela.size()}, dt_rela + 2, u64{24});
            dput(dt_flags, u64{8}, dt_flags_1, u64{0x00000001}, u64{0}, u64{0});
        } else {
            u64 no_symbols = rela_addr + 24 * relative.rela.size();
            put(u64{1} << 32 | 1, u64{0}, u64{0}, u64{0}, u64{0});
            if (syms) put(u64{0});
            put(dt_hash, no_symbols, dt_symtab, no_symbols + 16, dt_syment, u64{24}, dt_strtab, syms ? dynamic_addr - 8 : no_symbols + 16, dt_strsz, u64{1});
            put(dt_relr, relr_addr, dt_relrsz, u64{8 * relative.relr.size()}, dt_relrent, u64{8});
            if (!relative.rela.empty()) put(dt_rela, rela_addr, dt_rela + 1, u64{24 * relative.rela.size()}, dt_rela + 2, u64{24});
            put(dt_flags, u64{8}, dt_flags_1, u64{0x08000001}, u64{0}, u64{0});
        }
    }""",
)

patch(
    "src/os/linux/elf.cpp",
    "    put(16, u16(img.pie ? 3 : 2), u16{arch_info.elf_machine}, u32{1}, u64{image_base + text_off + img.entry}, u64{64});\n",
    "    put(16, u16(img.pie ? 3 : 2), u16{arch_info.elf_machine}, u32{1}, u64{img.shared ? 0 : image_base + text_off + img.entry}, u64{64});\n",
)

patch(
    "src/os/linux/elf.cpp",
    "    if (img.pie) segment(pt_phdr, pf_r, 64, 64, headers * 56, headers * 56, 8);\n",
    "    if (img.pie && !img.shared) segment(pt_phdr, pf_r, 64, 64, headers * 56, headers * 56, 8);\n",
)

# 9. src/rt/runtime/malloc.c: deadlock-free global spinlock around allocator entry points
#    (required when -shared demotes __thread allocator state so concurrent host threads can safely new/delete/vector)
patch(
    "src/rt/runtime/malloc.c",
    "long __ftl_heap_key;\n",
    "long __ftl_heap_key;\nint __ftl_shared_alloc_lock;\nstatic void* __ftl_malloc_nl(unsigned long n);\nstatic void __ftl_free_nl(void* p);\nstatic char* __ftl_alloc_nl(long n);\n",
)
patch(
    "src/rt/runtime/malloc.c",
    """void* malloc(unsigned long n) {
  if (n <= 1024) {
    long c = (long)((n + 15) >> 4);
    char* p = __ftl_free_lists[c];
    if (p) {
      if (__FTL_HARD) __ftl_pop(&__ftl_free_lists[c], p);
      else __ftl_free_lists[c] = *(char**)p;
      return p;
    }
  }
  return __ftl_malloc_slow(n);
}""",
    """static void* __ftl_malloc_nl(unsigned long n) {
  if (n <= 1024) {
    long c = (long)((n + 15) >> 4);
    char* p = __ftl_free_lists[c];
    if (p) {
      if (__FTL_HARD) __ftl_pop(&__ftl_free_lists[c], p);
      else __ftl_free_lists[c] = *(char**)p;
      return p;
    }
  }
  return __ftl_malloc_slow(n);
}
void* malloc(unsigned long n) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  void* r = __ftl_malloc_nl(n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}""",
)
patch(
    "src/rt/runtime/malloc.c",
    """  } else if (cls == 254) {
    void free(void* p);
    free(c - sz);
  }""",
    """  } else if (cls == 254) {
    __ftl_free_nl(c - sz);
  }""",
)
patch(
    "src/rt/runtime/malloc.c",
    """void free(void* p) {
  if (!p) return;""",
    """static void __ftl_free_nl(void* p) {
  if (!p) return;""",
)
patch(
    "src/rt/runtime/malloc.c",
    """  __ftl_free_lists[hc] = c;
}
char* __ftl_alloc(long n) {""",
    """  __ftl_free_lists[hc] = c;
}
void free(void* p) {
  if (!p) return;
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  __ftl_free_nl(p);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
}
static char* __ftl_alloc_nl(long n) {""",
)
patch(
    "src/rt/runtime/malloc.c",
    """  if (!__ftl_last_block_zeroed) memset(p, 0, (unsigned long)(n < __FTL_BIG_KEEP ? n : __FTL_BIG_KEEP));
  return p;
}
char* __ftl_alloc_raw(long n) {""",
    """  if (!__ftl_last_block_zeroed) memset(p, 0, (unsigned long)(n < __FTL_BIG_KEEP ? n : __FTL_BIG_KEEP));
  return p;
}
char* __ftl_alloc(long n) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  char* r = __ftl_alloc_nl(n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}
char* __ftl_alloc_raw(long n) {""",
)
patch(
    "src/rt/runtime/malloc.c",
    """char* __ftl_node_take(long n) {
  if ((unsigned long)n <= 1024) {
    long c = n > 0 ? (n + 15) >> 4 : 1;
    char* p = __ftl_free_lists[c];
    if (p) {
      if (__FTL_HARD) __ftl_pop(&__ftl_free_lists[c], p);
      else __ftl_free_lists[c] = *(char**)p;
      return p;
    }
    p = __ftl_run_next[c];
    if (p && p + (c << 4) <= __ftl_run_end[c]) {
      __ftl_run_next[c] = p + (c << 4);
      __ftl_mem_live += c << 4;
      return p;
    }
  }
  return __ftl_alloc(n);
}
__attribute__((noinline)) char* __ftl_node_alloc(long n) {
  if ((unsigned long)(n - 1) < 1024) {
    long c = (n + 15) >> 4;
    char* p = __ftl_run_next[c];
    if (!__ftl_free_lists[c] && p && p + (c << 4) <= __ftl_run_end[c]) {
      __ftl_run_next[c] = p + (c << 4);
      __ftl_mem_live += c << 4;
      return p;
    }
  }
  return __ftl_alloc(n);
}
void __ftl_node_free(char* p, long n) {
  if (!p) return;
  if ((unsigned long)(n - 1) >= 1024) {
    free(p);
    return;
  }
  long c = (n + 15) >> 4;
  if (__FTL_HARD) __ftl_protect(p, __ftl_free_lists[c]);
  else *(char**)p = __ftl_free_lists[c];
  __ftl_free_lists[c] = p;
  if (__builtin_ftl_threads_used() && __ftl_threaded && (__ftl_node_freed[c] += c << 4) > 524288) {
    __ftl_node_freed[c] = 0;
    __FTL_SPARE_LOCK();
    *(char**)(p + 8) = __ftl_spare_lists[c];
    __ftl_spare_lists[c] = p;
    __FTL_SPARE_UNLOCK();
    __ftl_free_lists[c] = 0;
  }
}""",
    """static char* __ftl_node_take_nl(long n) {
  if ((unsigned long)n <= 1024) {
    long c = n > 0 ? (n + 15) >> 4 : 1;
    char* p = __ftl_free_lists[c];
    if (p) {
      if (__FTL_HARD) __ftl_pop(&__ftl_free_lists[c], p);
      else __ftl_free_lists[c] = *(char**)p;
      return p;
    }
    p = __ftl_run_next[c];
    if (p && p + (c << 4) <= __ftl_run_end[c]) {
      __ftl_run_next[c] = p + (c << 4);
      __ftl_mem_live += c << 4;
      return p;
    }
  }
  return __ftl_alloc_nl(n);
}
char* __ftl_node_take(long n) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  char* r = __ftl_node_take_nl(n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}
static char* __ftl_node_alloc_nl(long n) {
  if ((unsigned long)(n - 1) < 1024) {
    long c = (n + 15) >> 4;
    char* p = __ftl_run_next[c];
    if (!__ftl_free_lists[c] && p && p + (c << 4) <= __ftl_run_end[c]) {
      __ftl_run_next[c] = p + (c << 4);
      __ftl_mem_live += c << 4;
      return p;
    }
  }
  return __ftl_alloc_nl(n);
}
__attribute__((noinline)) char* __ftl_node_alloc(long n) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  char* r = __ftl_node_alloc_nl(n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}
static void __ftl_node_free_nl(char* p, long n) {
  if (!p) return;
  if ((unsigned long)(n - 1) >= 1024) {
    __ftl_free_nl(p);
    return;
  }
  long c = (n + 15) >> 4;
  if (__FTL_HARD) __ftl_protect(p, __ftl_free_lists[c]);
  else *(char**)p = __ftl_free_lists[c];
  __ftl_free_lists[c] = p;
  if (__builtin_ftl_threads_used() && __ftl_threaded && (__ftl_node_freed[c] += c << 4) > 524288) {
    __ftl_node_freed[c] = 0;
    __FTL_SPARE_LOCK();
    *(char**)(p + 8) = __ftl_spare_lists[c];
    __ftl_spare_lists[c] = p;
    __FTL_SPARE_UNLOCK();
    __ftl_free_lists[c] = 0;
  }
}
void __ftl_node_free(char* p, long n) {
  if (!p) return;
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  __ftl_node_free_nl(p, n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
}""",
)
patch(
    "src/rt/runtime/malloc.c",
    """void* calloc(unsigned long n, unsigned long m) {
  unsigned long t = n * m;
  if ((m && t / m != n) || t > 0x7fffffffffffUL) { errno = 12; return 0; }
  if (t <= 1024 && __ftl_free_lists[(t + 15) >> 4]) return __ftl_alloc((long)t);
  char* p = (char*)__ftl_malloc_slow(t);
  if (!p) { errno = 12; return 0; }
  if (!__ftl_last_block_zeroed) memset(p, 0, t < __FTL_BIG_KEEP ? t : __FTL_BIG_KEEP);
  return p;
}
_Alignas(16) char __ftl_exc_spare[4][512];
int __ftl_exc_turn;
char* __ftl_alloc_exc(long n) {
  if ((unsigned long)n <= 1024 && __ftl_free_lists[(n + 15) >> 4]) return __ftl_alloc(n);
  char* p = (char*)__ftl_malloc_slow((unsigned long)n);
  if (p) return __ftl_last_block_zeroed ? p : (char*)memset(p, 0, (unsigned long)n);
  if (n > 496) __ftl_out_of_memory();
  p = __ftl_exc_spare[__FTL_XADD4(&__ftl_exc_turn, 1) & 3] + 16;
  return (char*)memset(p, 0, 496);
}""",
    """static void* __ftl_calloc_nl(unsigned long n, unsigned long m) {
  unsigned long t = n * m;
  if ((m && t / m != n) || t > 0x7fffffffffffUL) { errno = 12; return 0; }
  if (t <= 1024 && __ftl_free_lists[(t + 15) >> 4]) return __ftl_alloc_nl((long)t);
  char* p = (char*)__ftl_malloc_slow(t);
  if (!p) { errno = 12; return 0; }
  if (!__ftl_last_block_zeroed) memset(p, 0, t < __FTL_BIG_KEEP ? t : __FTL_BIG_KEEP);
  return p;
}
void* calloc(unsigned long n, unsigned long m) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  void* r = __ftl_calloc_nl(n, m);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}
_Alignas(16) char __ftl_exc_spare[4][512];
int __ftl_exc_turn;
static char* __ftl_alloc_exc_nl(long n) {
  if ((unsigned long)n <= 1024 && __ftl_free_lists[(n + 15) >> 4]) return __ftl_alloc_nl(n);
  char* p = (char*)__ftl_malloc_slow((unsigned long)n);
  if (p) return __ftl_last_block_zeroed ? p : (char*)memset(p, 0, (unsigned long)n);
  if (n > 496) __ftl_out_of_memory();
  p = __ftl_exc_spare[__FTL_XADD4(&__ftl_exc_turn, 1) & 3] + 16;
  return (char*)memset(p, 0, 496);
}
char* __ftl_alloc_exc(long n) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  char* r = __ftl_alloc_exc_nl(n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}""",
)
patch(
    "src/rt/runtime/malloc.c",
    """void* realloc(void* p, unsigned long n) {
  if (!p) return malloc(n);
  if (!n) {
    free(p);
    return 0;
  }
  if (n > 0x7fffffffffffUL) { errno = 12; return 0; }
  char* c = (char*)p;
  long hc = __ftl_hl_class(c);
  if (hc) {
    long old = hc << 4;
    if ((long)n <= old && (old <= 128 || (long)n > old / 2)) return p;
    void* q = malloc(n);
    if (!q) return (long)n <= old ? p : 0;
    memcpy(q, p, (unsigned long)(old < (long)n ? old : (long)n));
    free(p);
    return q;
  }""",
    """static void* __ftl_realloc_nl(void* p, unsigned long n) {
  if (!p) return __ftl_malloc_nl(n);
  if (!n) {
    __ftl_free_nl(p);
    return 0;
  }
  if (n > 0x7fffffffffffUL) { errno = 12; return 0; }
  char* c = (char*)p;
  long hc = __ftl_hl_class(c);
  if (hc) {
    long old = hc << 4;
    if ((long)n <= old && (old <= 128 || (long)n > old / 2)) return p;
    void* q = __ftl_malloc_nl(n);
    if (!q) return (long)n <= old ? p : 0;
    memcpy(q, p, (unsigned long)(old < (long)n ? old : (long)n));
    __ftl_free_nl(p);
    return q;
  }""",
)
patch(
    "src/rt/runtime/malloc.c",
    """copy:;
  void* q = malloc(n);
  if (!q) return (long)n <= old ? p : 0;
  memcpy(q, p, (unsigned long)(old < (long)n ? old : (long)n));
  free(p);
  return q;
}""",
    """copy:;
  void* q = __ftl_malloc_nl(n);
  if (!q) return (long)n <= old ? p : 0;
  memcpy(q, p, (unsigned long)(old < (long)n ? old : (long)n));
  __ftl_free_nl(p);
  return q;
}
void* realloc(void* p, unsigned long n) {
  __ftl_spin_lock(&__ftl_shared_alloc_lock);
  void* r = __ftl_realloc_nl(p, n);
  __ftl_spin_unlock(&__ftl_shared_alloc_lock);
  return r;
}""",
)

print("All FTLC patches applied cleanly!")
