// MIT License, see LICENSE
// FTLC plugin: `dotnet` — Bi-directional C++23 <-> .NET 8/9/10 P/Invoke interop toolkit
//
// Hooks used:
//   1. .provide (".cs")   : __import("SharedModels.cs") parses C# enums, structs & record structs at compile time
//                           and injects matching C++23 types marked [[dotnet::imported]] (failing on non-blittable C# types).
//   2. .derive ("handle") : class [[dotnet::handle]] Foo derives extern "C" RAII trampolines (create/destroy/methods)
//                           directly inside FTLC, even when Foo has std::vector / std::string private fields.
//   3. .check             : Whole-program ABI verifier on [[dotnet::interop]], [[dotnet::handle]], and callbacks.
//   4. .emit              : Emits <out>.out/Interop.g.cs (IDisposable handle wrappers, ReadOnlySpan/Span, UTF-8,
//                           delegate* unmanaged[Cdecl], VerifyImportedLayouts()) + <out>.out/InteropTrampolines.g.cpp
//                           + <out>.out/ImportedModels.g.hpp (for building a .so with g++/clang++ without duplication).

#include "plugin/plugin.h"

namespace Ftl::Plugins::DotNet {
using Ftl::Plugin::Attr;
using Ftl::Plugin::Decl;
using Ftl::Plugin::DeriveIn;
using Ftl::Plugin::Diags;
using Ftl::Plugin::Enumerator;
using Ftl::Plugin::Field;
using Ftl::Plugin::FileIn;
using Ftl::Plugin::Files;
using Ftl::Plugin::Out;
using Ftl::Plugin::Param;
using Ftl::Plugin::Program;
using Ftl::Plugin::Type;
using Ftl::Plugin::Value;

constexpr StringView kDefaultLib = "native";
constexpr StringView kDefaultNs = "NativeInterop";

bool is_interop(const Decl* d) {
    return d && (d->attr("dotnet", "interop") || d->attr("dotnet", "library") || d->attr("dotnet", "namespace") ||
                 d->attr("dotnet", "fast"));
}
bool is_fast(const Decl* d) { return d && d->attr("dotnet", "fast") != nullptr; }
bool is_imported(const Decl* d) { return d && d->attr("dotnet", "imported") != nullptr; }
bool is_handle(const Decl* d) { return d && d->attr("dotnet", "handle") != nullptr; }
bool is_known_dotnet_type(const Decl* d) { return is_interop(d) || is_imported(d); }

String cs_ident(StringView name) {
    if (usize pos = name.rfind("::"); pos != StringView::npos) name.remove_prefix(pos + 2);
    static constexpr StringView keywords[] = {
        "ref", "out", "in", "params", "event", "object", "string", "base", "lock",
        "checked", "unchecked", "fixed", "readonly", "internal", "delegate", "operator", "as", "is",
    };
    for (StringView kw : keywords)
        if (name == kw) return "@" + String(name);
    return String(name);
}

String to_pascal(StringView snake) {
    if (usize pos = snake.rfind("::"); pos != StringView::npos) snake.remove_prefix(pos + 2);
    String out;
    bool cap = true;
    for (char c : snake) {
        if (c == '_') {
            cap = true;
        } else {
            if (cap && c >= 'a' && c <= 'z') out += char(c - 'a' + 'A');
            else out += c;
            cap = false;
        }
    }
    return out.empty() ? String(snake) : out;
}

String cs_int_type(u64 size, bool is_unsigned) {
    switch (size) {
        case 1: return is_unsigned ? "byte" : "sbyte";
        case 2: return is_unsigned ? "ushort" : "short";
        case 4: return is_unsigned ? "uint" : "int";
        case 8: return is_unsigned ? "ulong" : "long";
        default: return "";
    }
}

String cpp_int_type(u64 size, bool is_unsigned) {
    switch (size) {
        case 1: return is_unsigned ? "std::uint8_t" : "std::int8_t";
        case 2: return is_unsigned ? "std::uint16_t" : "std::int16_t";
        case 4: return is_unsigned ? "std::uint32_t" : "std::int32_t";
        case 8: return is_unsigned ? "std::uint64_t" : "std::int64_t";
        default: return "";
    }
}

bool is_utf8_cstr(const Type* t) {
    return t && t->kind == Type::Kind::Pointer && t->base && t->base->kind == Type::Kind::Char &&
           t->base->is_const && !t->base->is_unsigned && (t->base->size == 1 || t->base->size == 0);
}

bool is_func_ptr(const Type* t) {
    return t && t->kind == Type::Kind::Pointer && t->base && t->base->kind == Type::Kind::Function;
}

bool is_len_name(StringView n) {
    return n == "count" || n == "len" || n == "length" || n == "n" || n == "size" ||
           n.ends_with("_count") || n.ends_with("_len") || n.ends_with("_length") || n.ends_with("_size");
}

bool is_int_len_type(const Type* t) {
    return t && t->kind == Type::Kind::Int && (t->size == 4 || t->size == 8);
}

bool is_handle_method(const Decl* m) {
    if (!m || !m->is(Decl::Kind::Function)) return false;
    if (m->is_ctor || m->is_dtor || m->is_static || m->is_virtual) return false;
    if (m->name.starts_with("operator") || m->name.starts_with("_")) return false;
    return true;
}

// Map a C++ Type to a blittable C# type string.
String cs_type(const Type* t, bool allow_void, bool in_struct, bool allow_utf8_str, String& why) {
    if (!t) return why = "unknown type", "";
    using K = Type::Kind;
    switch (t->kind) {
        case K::Void:
            if (allow_void) return "void";
            return why = "void is not a valid value type here", "";
        case K::Bool:
            return why = "C++ 'bool' is 1 byte, but C# 'bool' marshals as 4-byte Win32 BOOL (non-blittable); "
                         "use 'uint8_t' or 'int32_t' instead",
                   "";
        case K::Char:
            return cs_int_type(t->size ? t->size : 1, t->is_unsigned);
        case K::Int: {
            String s = cs_int_type(t->size, t->is_unsigned);
            if (s.empty()) why = "integer size " + std::to_string(t->size) + " bytes is not supported in .NET P/Invoke";
            return s;
        }
        case K::Float:
            if (t->size == 4) return "float";
            if (t->size == 8) return "double";
            return why = "floating-point size " + std::to_string(t->size) + " bytes has no .NET equivalent", "";
        case K::Enum: {
            if (!t->decl || !is_known_dotnet_type(t->decl)) {
                why = "enum '" + t->qualified + "' is not marked [[dotnet::interop]] or imported from .cs";
                return "";
            }
            return cs_ident(t->decl->name);
        }
        case K::Class: {
            if (!t->decl || !is_known_dotnet_type(t->decl)) {
                why = "type '" + t->qualified + "' is not marked [[dotnet::interop]] (non-blittable)";
                return "";
            }
            return cs_ident(t->decl->name);
        }
        case K::Pointer: {
            const Type* elem = t->base;
            if (!elem || elem->kind == K::Void) return in_struct ? "nint" : "void*";
            if (allow_utf8_str && is_utf8_cstr(t)) return "string";
            if (elem->kind == K::Class && elem->decl && is_handle(elem->decl)) return "nint";
            if (elem->kind == K::Function) {
                String args;
                for (usize i = 0; i < elem->params.size(); ++i) {
                    String pwhy;
                    String pt = cs_type(elem->params[i], false, false, false, pwhy);
                    if (pt.empty()) {
                        why = "callback parameter #" + std::to_string(i) + " is not blittable: " + pwhy;
                        return "";
                    }
                    if (!args.empty()) args += ", ";
                    args += pt;
                }
                String rwhy;
                String rt = cs_type(elem->base, true, false, false, rwhy);
                if (rt.empty()) {
                    why = "callback return type is not blittable: " + rwhy;
                    return "";
                }
                if (!args.empty()) args += ", ";
                args += rt;
                return "delegate* unmanaged[Cdecl]<" + args + ">";
            }
            String inner_why;
            String inner = cs_type(elem, false, false, false, inner_why);
            if (inner.empty()) {
                why = "pointer target '" + elem->name + "' is not blittable: " + inner_why;
                return "";
            }
            return inner + "*";
        }
        case K::Reference:
            return why = "C++ references cannot cross the .NET P/Invoke ABI directly; use a pointer instead", "";
        case K::Array: {
            if (!in_struct) return why = "raw C array parameter should be passed as a pointer", "";
            if (t->count <= 0) return why = "fixed array must have a positive compile-time bound", "";
            const Type* elem = t->base;
            if (!elem || (elem->kind != K::Int && elem->kind != K::Char && elem->kind != K::Float)) {
                why = "fixed-size C# 'fixed' buffer only supports primitive numeric elements (got '" +
                      (elem ? elem->name : String("?")) + "')";
                return "";
            }
            String inner_why;
            String inner = cs_type(elem, false, false, false, inner_why);
            if (inner.empty()) return why = inner_why, "";
            return inner;
        }
        default:
            return why = "type '" + t->name + "' is not blittable for .NET P/Invoke", "";
    }
}

// Reconstruct a clean C++ type spelling for generating extern "C" trampolines.
String cpp_type(const Type* t) {
    if (!t) return "void";
    using K = Type::Kind;
    switch (t->kind) {
        case K::Void: return "void";
        case K::Char:
            if (t->is_const && !t->is_unsigned) return "const char";
            return t->is_unsigned ? "std::uint8_t" : "char";
        case K::Int: return cpp_int_type(t->size, t->is_unsigned);
        case K::Float: return t->size == 4 ? "float" : "double";
        case K::Enum:
        case K::Class: return (t->is_const ? "const " : "") + t->qualified;
        case K::Pointer:
            if (!t->base || t->base->kind == K::Void) return (t->base && t->base->is_const) ? "const void*" : "void*";
            return cpp_type(t->base) + "*";
        default: return t->name;
    }
}

// Emit C++ extern "C" trampoline declarations/definitions for a [[dotnet::handle]] class.
String handle_trampolines_cpp(const Decl& d) {
    const String& T = d.qualified;
    String prefix = String(d.name) + "_";
    String c = "extern \"C\" {\n";
    c += T + "* " + prefix + "create() { return new " + T + "(); }\n";
    c += "void " + prefix + "destroy(" + T + "* self) { delete self; }\n";
    for (const Decl* m : d.members) {
        if (!is_handle_method(m)) continue;
        String ret = cpp_type(m->type);
        c += ret + " " + prefix + String(m->name) + "(";
        c += (m->is_const_method ? "const " : "") + T + "* self";
        String call_args;
        for (usize i = 0; i < m->params.size(); ++i) {
            const Param& prm = m->params[i];
            String pname = prm.name.empty() ? ("arg" + std::to_string(i)) : String(prm.name);
            c += ", ";
            if (is_func_ptr(prm.type)) {
                const Type* fn = prm.type->base;
                c += cpp_type(fn->base) + " (*" + pname + ")(";
                for (usize k = 0; k < fn->params.size(); ++k) {
                    if (k) c += ", ";
                    c += cpp_type(fn->params[k]);
                }
                c += ")";
            } else {
                c += cpp_type(prm.type) + " " + pname;
            }
            if (i) call_args += ", ";
            call_args += pname;
        }
        c += ") { ";
        if (ret != "void") c += "return ";
        c += "self->" + String(m->name) + "(" + call_args + "); }\n";
    }
    c += "}\n";
    return c;
}

// ============================================================================
// 1. .derive("handle"): injects extern "C" RAII trampolines directly into FTLC
// ============================================================================
void derive_handle(const DeriveIn& in, Out& out) {
    const Decl& d = in.decl;
    if (!d.is(Decl::Kind::Class) || d.is_union) {
        out.error(in.attr.pos, "[[dotnet::handle]] goes on a C++ class or struct");
        return;
    }
    out.code_at(handle_trampolines_cpp(d), d.pos);
}

// ============================================================================
// 2. .provide(".cs"): __import("SharedModels.cs") -> C++23 enums & structs
// ============================================================================
struct CsScanner {
    StringView s;
    usize i = 0;

    void skip_ws() {
        while (i < s.size()) {
            char c = s[i];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++i;
            } else if (i + 1 < s.size() && c == '/' && s[i + 1] == '/') {
                i += 2;
                while (i < s.size() && s[i] != '\n') ++i;
            } else if (i + 1 < s.size() && c == '/' && s[i + 1] == '*') {
                i += 2;
                while (i + 1 < s.size() && !(s[i] == '*' && s[i + 1] == '/')) ++i;
                if (i + 1 < s.size()) i += 2;
            } else {
                break;
            }
        }
    }

    static bool is_id_start(char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || c == '@';
    }
    static bool is_id_char(char c) { return is_id_start(c) || (c >= '0' && c <= '9'); }

    struct Tok {
        StringView text;
        u32 pos = 0;
        bool is_ident = false;
        bool is_num = false;
    };

    Tok next() {
        skip_ws();
        if (i >= s.size()) return {};
        u32 at = u32(i);
        char c = s[i];
        if (is_id_start(c)) {
            usize start = i++;
            while (i < s.size() && is_id_char(s[i])) ++i;
            return {s.substr(start, i - start), at, true, false};
        }
        if ((c >= '0' && c <= '9') || (c == '-' && i + 1 < s.size() && s[i + 1] >= '0' && s[i + 1] <= '9')) {
            usize start = i++;
            while (i < s.size() && (is_id_char(s[i]) || s[i] == '.')) ++i;
            return {s.substr(start, i - start), at, false, true};
        }
        if (c == '"') {
            usize start = i++;
            while (i < s.size() && s[i] != '"') {
                if (s[i] == '\\' && i + 1 < s.size()) ++i;
                ++i;
            }
            if (i < s.size()) ++i;
            return {s.substr(start, i - start), at, false, false};
        }
        ++i;
        return {s.substr(at, 1), at, false, false};
    }

    Tok peek() {
        usize saved = i;
        Tok t = next();
        i = saved;
        return t;
    }

    void skip_balanced(char open, char close) {
        int depth = 1;
        while (depth > 0 && i < s.size()) {
            Tok t = next();
            if (t.text.empty()) break;
            if (t.text.size() == 1 && t.text[0] == open) ++depth;
            else if (t.text.size() == 1 && t.text[0] == close) --depth;
        }
    }
};

String map_cs_type_to_cpp(StringView cs_ty, u32 pos, Out& out) {
    if (cs_ty == "sbyte" || cs_ty == "SByte") return "std::int8_t";
    if (cs_ty == "byte" || cs_ty == "Byte") return "std::uint8_t";
    if (cs_ty == "short" || cs_ty == "Int16") return "std::int16_t";
    if (cs_ty == "ushort" || cs_ty == "UInt16") return "std::uint16_t";
    if (cs_ty == "int" || cs_ty == "Int32") return "std::int32_t";
    if (cs_ty == "uint" || cs_ty == "UInt32") return "std::uint32_t";
    if (cs_ty == "long" || cs_ty == "Int64") return "std::int64_t";
    if (cs_ty == "ulong" || cs_ty == "UInt64") return "std::uint64_t";
    if (cs_ty == "float" || cs_ty == "Single") return "float";
    if (cs_ty == "double" || cs_ty == "Double") return "double";
    if (cs_ty == "nint" || cs_ty == "IntPtr") return "std::intptr_t";
    if (cs_ty == "nuint" || cs_ty == "UIntPtr") return "std::uintptr_t";
    if (cs_ty == "bool" || cs_ty == "Boolean") {
        out.error(pos, "C# 'bool' is not blittable across P/Invoke (marshals as 4-byte Win32 BOOL); use 'byte' or 'int'");
        return "";
    }
    if (cs_ty == "string" || cs_ty == "String" || cs_ty == "object" || cs_ty == "decimal") {
        out.error(pos, "C# type '" + String(cs_ty) + "' is not blittable and cannot be imported into a C++ struct");
        return "";
    }
    return String(cs_ty);  // user-defined enum or nested struct
}

bool is_cs_modifier(StringView w) {
    return w == "public" || w == "internal" || w == "private" || w == "protected" ||
           w == "readonly" || w == "partial" || w == "unsafe" || w == "sealed" || w == "static" || w == "ref";
}

void provide_cs(const FileIn& in, Out& out) {
    CsScanner sc{in.bytes, 0};
    String cs_ns;
    String code;

    while (true) {
        auto t = sc.next();
        if (t.text.empty()) break;

        if (t.text == "[") {
            sc.skip_balanced('[', ']');
            continue;
        }
        if (t.text == "using") {
            while (true) {
                auto u = sc.next();
                if (u.text.empty() || u.text == ";") break;
            }
            continue;
        }
        if (t.text == "namespace") {
            String ns;
            while (true) {
                auto u = sc.next();
                if (u.text.empty() || u.text == ";" || u.text == "{") break;
                ns += String(u.text);
            }
            cs_ns = ns;
            continue;
        }
        if (t.text == "{" || t.text == "}" || t.text == ";") continue;

        bool is_record = false;
        while (is_cs_modifier(t.text) || t.text == "record") {
            if (t.text == "record") is_record = true;
            t = sc.next();
            if (t.text.empty()) break;
        }

        if (t.text == "enum") {
            auto name = sc.next();
            String uty = "std::int32_t";
            if (sc.peek().text == ":") {
                sc.next();
                auto bt = sc.next();
                uty = map_cs_type_to_cpp(bt.text, bt.pos, out);
                if (uty.empty()) return;
            }
            if (sc.next().text != "{") {
                out.error(name.pos, "expected '{' after C# enum '" + String(name.text) + "'");
                return;
            }
            code += "enum class [[dotnet::imported";
            if (!cs_ns.empty()) code += "(\"" + cs_ns + "\")";
            code += "]] " + String(name.text) + " : " + uty + " {\n";
            while (true) {
                auto e = sc.next();
                if (e.text.empty() || e.text == "}") break;
                if (e.text == ",") continue;
                code += "    " + String(e.text);
                if (sc.peek().text == "=") {
                    sc.next();
                    auto val = sc.next();
                    code += " = " + String(val.text);
                }
                code += ",\n";
            }
            code += "};\n";
            continue;
        }

        if (t.text == "struct") {
            auto name = sc.next();
            if (!name.is_ident) {
                out.error(name.pos, "expected C# struct name");
                return;
            }
            code += "struct [[dotnet::imported";
            if (!cs_ns.empty()) code += "(\"" + cs_ns + "\")";
            code += "]] " + String(name.text) + " {\n";

            // Support C# `public record struct Quote(Side Side, double Price, long Id, int Qty);`
            if (is_record && sc.peek().text == "(") {
                sc.next();
                while (true) {
                    if (sc.peek().text == ")" || sc.peek().text.empty()) {
                        sc.next();
                        break;
                    }
                    if (sc.peek().text == "[") {
                        sc.next();
                        sc.skip_balanced('[', ']');
                        continue;
                    }
                    auto ft = sc.next();
                    auto fn = sc.next();
                    String cpp_ft = map_cs_type_to_cpp(ft.text, ft.pos, out);
                    if (cpp_ft.empty()) return;
                    if (cpp_ft == fn.text) cpp_ft = "::" + cpp_ft;
                    code += "    " + cpp_ft + " " + String(fn.text) + ";\n";
                    if (sc.peek().text == ",") sc.next();
                }
                if (sc.peek().text == ";") sc.next();
                else if (sc.peek().text == "{") {
                    sc.next();
                    sc.skip_balanced('{', '}');
                }
                code += "};\n";
                continue;
            }

            if (sc.next().text != "{") {
                out.error(name.pos, "expected '{' after C# struct '" + String(name.text) + "'");
                return;
            }
            while (true) {
                auto f = sc.next();
                if (f.text.empty() || f.text == "}") break;
                if (f.text == "[") {
                    sc.skip_balanced('[', ']');
                    continue;
                }
                while (is_cs_modifier(f.text)) f = sc.next();
                if (f.text == "}") break;
                auto fn = sc.next();
                // Skip properties/methods if encountered inside a struct
                if (sc.peek().text == "(") {
                    sc.next();
                    sc.skip_balanced('(', ')');
                    if (sc.peek().text == "{") {
                        sc.next();
                        sc.skip_balanced('{', '}');
                    } else if (sc.peek().text == "=") {
                        while (true) {
                            auto x = sc.next();
                            if (x.text.empty() || x.text == ";") break;
                        }
                    }
                    continue;
                }
                if (sc.peek().text == "{") {
                    sc.next();
                    sc.skip_balanced('{', '}');
                    continue;
                }
                String cpp_ft = map_cs_type_to_cpp(f.text, f.pos, out);
                if (cpp_ft.empty()) return;
                if (cpp_ft == fn.text) cpp_ft = "::" + cpp_ft;
                code += "    " + cpp_ft + " " + String(fn.text) + ";\n";
                while (true) {
                    auto x = sc.next();
                    if (x.text.empty() || x.text == ";") break;
                }
            }
            code += "};\n";
            continue;
        }
    }

    if (!code.empty()) out.code(code, 0);
}

// ============================================================================
// 3. .check: Whole-program ABI verification for interop, handles, & callbacks
// ============================================================================
String library_name(const Decl& d, const Program& p) {
    auto from_attr = [](const Attr* a) -> String {
        if (a && a->args.size() == 1 && a->args[0].kind == Value::Kind::String && !a->args[0].s.empty())
            return a->args[0].s;
        return "";
    };
    if (String s = from_attr(d.attr("dotnet", "library")); !s.empty()) return s;
    if (String s = from_attr(d.attr("dotnet", "interop")); !s.empty()) return s;
    if (String s = from_attr(d.attr("dotnet", "handle")); !s.empty()) return s;
    for (const Decl* other : p.decls)
        if (String s = from_attr(other->attr("dotnet", "library")); !s.empty()) return s;
    return String(kDefaultLib);
}

String namespace_name(const Program& p) {
    for (const Decl* d : p.decls)
        if (const Attr* a = d->attr("dotnet", "namespace"))
            if (a->args.size() == 1 && a->args[0].kind == Value::Kind::String && !a->args[0].s.empty())
                return a->args[0].s;
    return String(kDefaultNs);
}

void check_attr_args(const Attr& a, Diags& out) {
    if (a.name == "library" || a.name == "namespace") {
        if (a.args.size() != 1 || a.args[0].kind != Value::Kind::String || a.args[0].s.empty())
            out.error(a.pos, "[[dotnet::" + String(a.name) + "]] requires a non-empty string argument");
    } else if (a.name == "interop" || a.name == "handle") {
        if (a.args.size() > 1 || (a.args.size() == 1 && (a.args[0].kind != Value::Kind::String || a.args[0].s.empty())))
            out.error(a.pos, "[[dotnet::" + String(a.name) + "]] takes either no arguments or a library name string");
    }
}

void check_struct(const Decl& d, Diags& out) {
    if (d.is_union) return out.error(d.pos, "[[dotnet::interop]] cannot be used on union '" + d.qualified + "'");
    if (!d.bases.empty()) return out.error(d.pos, "[[dotnet::interop]] struct '" + d.qualified + "' cannot have base classes");
    if (!d.type || d.type->size == 0)
        return out.error(d.pos, "[[dotnet::interop]] struct '" + d.qualified + "' has no layout or zero size");
    if (!d.fields.empty() && d.fields[0].offset > 0)
        return out.error(d.pos, "[[dotnet::interop]] struct '" + d.qualified + "' has hidden leading bytes (offset " +
                                    std::to_string(d.fields[0].offset) + ", likely a vtable pointer)");
    for (const Field& f : d.fields) {
        if (f.bit_width) {
            out.error(f.pos, "bit-field '" + String(f.name) + "' cannot be mapped to .NET StructLayout");
            continue;
        }
        if (f.in_union) {
            out.error(f.pos, "union field '" + String(f.name) + "' is not supported by [[dotnet::interop]]");
            continue;
        }
        String why;
        if (cs_type(f.type, false, true, false, why).empty()) {
            out.error(f.pos, "field '" + String(f.name) + "' is not .NET blittable: " + why);
            out.note(d.pos, "while checking [[dotnet::interop]] struct '" + d.qualified + "'");
        }
    }
}

void check_enum(const Decl& d, Diags& out) {
    const Type* base = d.type ? d.type->base : nullptr;
    if (!base || (base->kind != Type::Kind::Int && base->kind != Type::Kind::Char)) {
        out.error(d.pos, "[[dotnet::interop]] enum '" + d.qualified + "' must have a standard integer underlying type");
        return;
    }
    if (cs_int_type(base->size ? base->size : 1, base->is_unsigned).empty())
        out.error(d.pos, "[[dotnet::interop]] enum '" + d.qualified + "' has unsupported underlying size");
}

void check_signature(const Decl& fn, Diags& out) {
    String why;
    if (cs_type(fn.type, true, false, false, why).empty())
        out.error(fn.pos, "return type of '" + fn.qualified + "' is not .NET blittable: " + why);
    bool fast = is_fast(&fn);
    for (usize i = 0; i < fn.params.size(); ++i) {
        const Param& prm = fn.params[i];
        String pwhy;
        if (cs_type(prm.type, false, false, true, pwhy).empty()) {
            String pname = prm.name.empty() ? ("#" + std::to_string(i)) : ("'" + String(prm.name) + "'");
            out.error(fn.pos, "parameter " + pname + " of '" + fn.qualified + "' is not .NET blittable: " + pwhy);
        }
        if (fast && is_func_ptr(prm.type)) {
            out.error(fn.pos, "[[dotnet::fast]] (SuppressGCTransition) cannot be used on '" + fn.qualified +
                                  "' because it takes a callback into .NET (re-entering managed code without a GC transition crashes the CLR)");
        }
        if (fast && is_utf8_cstr(prm.type)) {
            out.error(fn.pos, "[[dotnet::fast]] (SuppressGCTransition) cannot be used on '" + fn.qualified +
                                  "' with UTF-8 string marshaling (use raw byte* + length instead)");
        }
    }
}

void check_handle(const Decl& d, Diags& out) {
    if (!d.is(Decl::Kind::Class) || d.is_union) {
        out.error(d.pos, "[[dotnet::handle]] only applies to C++ classes or structs");
        return;
    }
    for (const Decl* m : d.members) {
        if (!is_handle_method(m)) continue;
        check_signature(*m, out);
    }
}

void check(const Program& p, Diags& out) {
    for (const Decl* d : p.decls) {
        if (is_handle(d)) {
            for (const Attr& a : d->attrs)
                if (a.ns == "dotnet") check_attr_args(a, out);
            check_handle(*d, out);
            continue;
        }
        if (!is_interop(d)) continue;
        for (const Attr& a : d->attrs)
            if (a.ns == "dotnet") check_attr_args(a, out);
        if (d->is(Decl::Kind::Class)) check_struct(*d, out);
        else if (d->is(Decl::Kind::Enum)) check_enum(*d, out);
        else if (d->is(Decl::Kind::Function)) {
            if (d->is_method || d->is_ctor || d->is_dtor || d->is_virtual) {
                out.error(d->pos, "[[dotnet::interop]] function '" + d->qualified + "' must be a free function");
                continue;
            }
            check_signature(*d, out);
        } else {
            out.error(d->pos, "[[dotnet::interop]] only applies to structs, enums, and free functions");
        }
    }
}

// ============================================================================
// 4. .emit: Interop.g.cs + InteropTrampolines.g.cpp + ImportedModels.g.hpp
// ============================================================================
bool is_span_pair(const Vec<Param>& params, usize i) {
    if (i + 1 >= params.size()) return false;
    const Type* pt = params[i].type;
    const Type* lt = params[i + 1].type;
    if (!pt || pt->kind != Type::Kind::Pointer || !pt->base) return false;
    if (pt->base->kind == Type::Kind::Void || pt->base->kind == Type::Kind::Function) return false;
    if (is_utf8_cstr(pt)) return false;
    return is_int_len_type(lt) && is_len_name(params[i + 1].name);
}

void emit_safe_wrapper(String& cs, StringView cs_method_name, StringView raw_call_name, const Decl& fn,
                       bool is_instance, StringView indent) {
    String why;
    String ret = cs_type(fn.type, true, false, false, why);
    bool wrapper_unsafe = (fn.type && fn.type->kind == Type::Kind::Pointer);
    bool has_fixed = false;

    String sig_params;
    Vec<String> fixed_lines;
    Vec<String> call_args;
    if (is_instance) call_args.push_back("_handle");

    for (usize i = 0; i < fn.params.size(); ++i) {
        const Param& prm = fn.params[i];
        String pname = prm.name.empty() ? ("arg" + std::to_string(i)) : cs_ident(prm.name);
        if (!sig_params.empty()) sig_params += ", ";

        if (is_span_pair(fn.params, i)) {
            String elem = cs_type(prm.type->base, false, false, false, why);
            String span_ty = (prm.type->base->is_const ? "ReadOnlySpan<" : "Span<") + elem + ">";
            sig_params += span_ty + " " + pname;
            String ptr_name = pname + "Ptr";
            fixed_lines.push_back("fixed (" + elem + "* " + ptr_name + " = " + pname + ")");
            has_fixed = true;
            call_args.push_back(ptr_name);
            String len_ty = cs_type(fn.params[i + 1].type, false, false, false, why);
            call_args.push_back("(" + len_ty + ")" + pname + ".Length");
            ++i;
        } else if (is_utf8_cstr(prm.type)) {
            sig_params += "string " + pname;
            call_args.push_back(pname);
        } else if (is_func_ptr(prm.type)) {
            wrapper_unsafe = true;
            sig_params += cs_type(prm.type, false, false, false, why) + " " + pname;
            call_args.push_back(pname);
        } else if (prm.type->kind == Type::Kind::Pointer && prm.type->base &&
                   prm.type->base->kind != Type::Kind::Void &&
                   !(prm.type->base->kind == Type::Kind::Class && prm.type->base->decl && is_handle(prm.type->base->decl))) {
            String elem = cs_type(prm.type->base, false, false, false, why);
            String mod = prm.type->base->is_const ? "in " : "ref ";
            sig_params += mod + elem + " " + pname;
            String ptr_name = pname + "Ptr";
            fixed_lines.push_back("fixed (" + elem + "* " + ptr_name + " = &" + pname + ")");
            has_fixed = true;
            call_args.push_back(ptr_name);
        } else {
            if (prm.type->kind == Type::Kind::Pointer &&
                !(prm.type->base && prm.type->base->kind == Type::Kind::Class && prm.type->base->decl &&
                  is_handle(prm.type->base->decl)))
                wrapper_unsafe = true;
            sig_params += cs_type(prm.type, false, false, true, why) + " " + pname;
            call_args.push_back(pname);
        }
    }

    cs += String(indent) + "public " + (is_instance ? "" : "static ");
    if (wrapper_unsafe) cs += "unsafe ";
    cs += ret + " " + String(cs_method_name) + "(" + sig_params + ")\n" + String(indent) + "{\n";
    String ind = String(indent) + "    ";
    if (is_instance) cs += ind + "ObjectDisposedException.ThrowIf(_handle == 0, this);\n";
    if (has_fixed && !wrapper_unsafe) {
        cs += ind + "unsafe\n" + ind + "{\n";
        ind += "    ";
    }
    for (const String& fl : fixed_lines) {
        cs += ind + fl + "\n";
        ind += "    ";
    }
    cs += ind;
    if (ret != "void") cs += "return ";
    cs += String(raw_call_name) + "(";
    for (usize k = 0; k < call_args.size(); ++k) {
        if (k) cs += ", ";
        cs += call_args[k];
    }
    cs += ");\n";
    if (has_fixed && !wrapper_unsafe) cs += String(indent) + "    }\n";
    cs += String(indent) + "}\n\n";
}

void emit_raw_import(String& cs, StringView lib, StringView entry_point, const Decl& fn, bool has_self) {
    String why;
    String ret = cs_type(fn.type, true, false, false, why);
    bool uses_utf8 = false;
    for (const Param& prm : fn.params) uses_utf8 |= is_utf8_cstr(prm.type);

    cs += "        [LibraryImport(\"" + String(lib) + "\", EntryPoint = \"" + String(entry_point) + "\"";
    if (uses_utf8) cs += ", StringMarshalling = StringMarshalling.Utf8";
    cs += ")]\n";
    if (is_fast(&fn))
        cs += "        [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl), typeof(CallConvSuppressGCTransition)])]\n";
    else
        cs += "        [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]\n";
    cs += "        public static partial " + ret + " " + String(entry_point) + "(";
    bool first = true;
    if (has_self) {
        cs += "nint self";
        first = false;
    }
    for (usize i = 0; i < fn.params.size(); ++i) {
        if (!first) cs += ", ";
        first = false;
        const Param& prm = fn.params[i];
        String pty = cs_type(prm.type, false, false, true, why);
        String pname = prm.name.empty() ? ("arg" + std::to_string(i)) : cs_ident(prm.name);
        cs += pty + " " + pname;
    }
    cs += ");\n\n";
}

void emit(const Program& p, Files& files) {
    Vec<const Decl*> enums, structs, funcs, handles, imported_enums, imported_structs;
    Vec<String> imported_namespaces;
    auto add_ns = [&](StringView ns) {
        if (ns.empty()) return;
        for (const String& x : imported_namespaces)
            if (x == ns) return;
        imported_namespaces.push_back(String(ns));
    };

    for (const Decl* d : p.decls) {
        if (is_handle(d)) {
            handles.push_back(d);
            continue;
        }
        if (is_imported(d)) {
            if (const Attr* a = d->attr("dotnet", "imported"))
                if (a->args.size() == 1 && a->args[0].kind == Value::Kind::String) add_ns(a->args[0].s);
            if (d->is(Decl::Kind::Enum)) imported_enums.push_back(d);
            else if (d->is(Decl::Kind::Class)) imported_structs.push_back(d);
            continue;
        }
        if (!is_interop(d)) continue;
        if (d->is(Decl::Kind::Enum)) enums.push_back(d);
        else if (d->is(Decl::Kind::Class)) structs.push_back(d);
        else if (d->is(Decl::Kind::Function)) funcs.push_back(d);
    }

    if (enums.empty() && structs.empty() && funcs.empty() && handles.empty() && imported_structs.empty()) return;

    String target_ns = namespace_name(p);
    String cs;
    cs += "// <auto-generated by ftlc dotnet plugin — do not edit>\n";
    cs += "#nullable enable\n";
    cs += "using System;\n";
    cs += "using System.Runtime.CompilerServices;\n";
    cs += "using System.Runtime.InteropServices;\n";
    for (const String& ins : imported_namespaces)
        if (ins != target_ns) cs += "using " + ins + ";\n";
    cs += "\nnamespace " + target_ns + ";\n\n";

    // 1. C++-defined enums
    for (const Decl* d : enums) {
        const Type* base = d->type->base;
        String uty = cs_int_type(base->size ? base->size : 1, base->is_unsigned);
        cs += "public enum " + cs_ident(d->name) + " : " + uty + "\n{\n";
        for (const Enumerator& e : d->enumerators)
            cs += "    " + cs_ident(e.name) + " = " + std::to_string(e.value) + ",\n";
        cs += "}\n\n";
    }

    // 2. C++-defined structs
    for (const Decl* d : structs) {
        bool needs_unsafe = false;
        for (const Field& f : d->fields)
            if (f.type && (f.type->kind == Type::Kind::Array ||
                           (f.type->kind == Type::Kind::Pointer && f.type->base &&
                            f.type->base->kind != Type::Kind::Void)))
                needs_unsafe = true;

        cs += "[StructLayout(LayoutKind.Explicit, Size = " + std::to_string(d->type->size) + ")]\n";
        cs += "public ";
        if (needs_unsafe) cs += "unsafe ";
        cs += "struct " + cs_ident(d->name) + "\n{\n";
        for (const Field& f : d->fields) {
            String why;
            String ty = cs_type(f.type, false, true, false, why);
            cs += "    [FieldOffset(" + std::to_string(f.offset) + ")] public ";
            if (f.type->kind == Type::Kind::Array)
                cs += "fixed " + ty + " " + cs_ident(f.name) + "[" + std::to_string(f.type->count) + "];\n";
            else
                cs += ty + " " + cs_ident(f.name) + ";\n";
        }
        cs += "}\n\n";
    }

    // 3. Opaque C++ class handles -> IDisposable RAII C# classes
    for (const Decl* d : handles) {
        String cname = cs_ident(d->name);
        String prefix = String(d->name) + "_";
        cs += "public sealed class " + cname + " : IDisposable\n{\n";
        cs += "    private nint _handle;\n";
        cs += "    public bool IsDisposed => _handle == 0;\n\n";
        cs += "    public " + cname + "()\n    {\n";
        cs += "        _handle = Native.Raw." + prefix + "create();\n";
        cs += "        if (_handle == 0) throw new OutOfMemoryException(\"Failed to allocate native " + cname + "\");\n";
        cs += "    }\n\n";
        for (const Decl* m : d->members) {
            if (!is_handle_method(m)) continue;
            emit_safe_wrapper(cs, to_pascal(m->name), "Native.Raw." + prefix + String(m->name), *m, true, "    ");
        }
        cs += "    public void Dispose()\n    {\n";
        cs += "        if (_handle != 0)\n        {\n";
        cs += "            Native.Raw." + prefix + "destroy(_handle);\n";
        cs += "            _handle = 0;\n";
        cs += "        }\n";
        cs += "        GC.SuppressFinalize(this);\n";
        cs += "    }\n\n";
        cs += "    ~" + cname + "()\n    {\n";
        cs += "        if (_handle != 0)\n        {\n";
        cs += "            Native.Raw." + prefix + "destroy(_handle);\n";
        cs += "            _handle = 0;\n";
        cs += "        }\n";
        cs += "    }\n";
        cs += "}\n\n";
    }

    // 4. Native static facade + VerifyImportedLayouts() + Raw [LibraryImport] class
    cs += "public static partial class Native\n{\n";

    if (!imported_structs.empty()) {
        cs += "    /// <summary>Verifies that C# struct sizes &amp; field offsets match FTLC's C++ layout byte-for-byte.</summary>\n";
        cs += "    public static void VerifyImportedLayouts()\n    {\n";
        for (const Decl* d : imported_structs) {
            String sname = cs_ident(d->name);
            cs += "        if (Unsafe.SizeOf<" + sname + ">() != " + std::to_string(d->type->size) + ")\n";
            cs += "            throw new InvalidOperationException($\"ABI size mismatch for " + sname +
                  ": C#={Unsafe.SizeOf<" + sname + ">()} vs C++=" + std::to_string(d->type->size) + "\");\n";
            for (const Field& f : d->fields) {
                String fname = cs_ident(f.name);
                cs += "        if (Marshal.OffsetOf<" + sname + ">(nameof(" + sname + "." + fname + ")) != (nint)" +
                      std::to_string(f.offset) + ")\n";
                cs += "            throw new InvalidOperationException($\"ABI offset mismatch for " + sname + "." +
                      fname + "\");\n";
            }
        }
        cs += "    }\n\n";
    }

    for (const Decl* d : funcs)
        emit_safe_wrapper(cs, to_pascal(d->name), "Raw." + cs_ident(d->name), *d, false, "    ");

    cs += "    public static unsafe partial class Raw\n    {\n";
    for (const Decl* d : funcs)
        emit_raw_import(cs, library_name(*d, p), d->name, *d, false);

    for (const Decl* d : handles) {
        String lib = library_name(*d, p);
        String prefix = String(d->name) + "_";
        cs += "        [LibraryImport(\"" + lib + "\", EntryPoint = \"" + prefix + "create\")]\n";
        cs += "        [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]\n";
        cs += "        public static partial nint " + prefix + "create();\n\n";
        cs += "        [LibraryImport(\"" + lib + "\", EntryPoint = \"" + prefix + "destroy\")]\n";
        cs += "        [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]\n";
        cs += "        public static partial void " + prefix + "destroy(nint self);\n\n";
        for (const Decl* m : d->members) {
            if (!is_handle_method(m)) continue;
            emit_raw_import(cs, lib, prefix + String(m->name), *m, true);
        }
    }
    cs += "    }\n";
    cs += "}\n";

    files.write("Interop.g.cs", cs);

    // 5. Companion C++ files for g++/clang++ -shared builds (zero duplication!)
    if (!imported_enums.empty() || !imported_structs.empty()) {
        String hpp = "// <auto-generated by ftlc dotnet plugin from __import(\"*.cs\") — do not edit>\n#pragma once\n#include <cstdint>\n\n";
        for (const Decl* d : imported_enums) {
            const Type* base = d->type->base;
            hpp += "enum class " + String(d->name) + " : " + cpp_int_type(base->size ? base->size : 1, base->is_unsigned) + " {\n";
            for (const Enumerator& e : d->enumerators)
                hpp += "    " + String(e.name) + " = " + std::to_string(e.value) + ",\n";
            hpp += "};\n\n";
        }
        for (const Decl* d : imported_structs) {
            hpp += "struct " + String(d->name) + " {\n";
            for (const Field& f : d->fields) {
                String ft = cpp_type(f.type);
                if (ft == f.name) ft = "::" + ft;
                hpp += "    " + ft + " " + String(f.name) + ";\n";
            }
            hpp += "};\n";
            hpp += "static_assert(sizeof(" + String(d->name) + ") == " + std::to_string(d->type->size) + ");\n\n";
        }
        files.write("ImportedModels.g.hpp", hpp);
    }

    if (!handles.empty()) {
        String tramp = "// <auto-generated by ftlc dotnet plugin for [[dotnet::handle]] — do not edit>\n";
        for (const Decl* d : handles) tramp += handle_trampolines_cpp(*d) + "\n";
        files.write("InteropTrampolines.g.cpp", tramp);
    }
}

}

FTLC_PLUGIN({.name = "dotnet",
             .providers = {".cs"},
             .provide = Ftl::Plugins::DotNet::provide_cs,
             .derives = {"handle"},
             .derive = Ftl::Plugins::DotNet::derive_handle,
             .check = Ftl::Plugins::DotNet::check,
             .emit = Ftl::Plugins::DotNet::emit,
             .support_headers = {"cstdint"},
             .attributes = {"interop", "library", "namespace", "imported", "fast"}});
