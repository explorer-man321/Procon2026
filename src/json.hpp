// Minimal JSON parser/writer (no dependencies). Enough for HEXUDON payloads.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>

namespace js {

struct Value {
    enum Type { Null, Bool, Num, Str, Arr, Obj } t = Null;
    bool b = false;
    double n = 0;
    std::string s;
    std::vector<Value> a;
    std::vector<std::pair<std::string, Value>> o;

    bool isNull() const { return t == Null; }
    bool has(const std::string& k) const {
        if (t != Obj) return false;
        for (auto& kv : o) if (kv.first == k) return true;
        return false;
    }
    const Value& operator[](const std::string& k) const {
        static Value nul;
        if (t != Obj) return nul;
        for (auto& kv : o) if (kv.first == k) return kv.second;
        return nul;
    }
    const Value& operator[](size_t i) const { return a.at(i); }
    size_t size() const { return t == Arr ? a.size() : (t == Obj ? o.size() : 0); }
    long long i() const { return (long long)(n < 0 ? n - 0.5 : n + 0.5); }
    double d() const { return n; }
};

struct Parser {
    const char* p; const char* e;
    explicit Parser(const std::string& s) : p(s.data()), e(s.data() + s.size()) {}
    void ws() { while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) ++p; }
    [[noreturn]] void fail(const char* m) { throw std::runtime_error(std::string("json: ") + m); }
    Value parse() { ws(); Value v = val(); return v; }
    Value val() {
        ws();
        if (p >= e) fail("eof");
        Value v;
        char c = *p;
        if (c == '{') {
            v.t = Value::Obj; ++p; ws();
            if (p < e && *p == '}') { ++p; return v; }
            while (true) {
                ws(); if (*p != '"') fail("key");
                std::string k = str(); ws();
                if (*p != ':') fail(":");
                ++p;
                v.o.emplace_back(std::move(k), val()); ws();
                if (*p == ',') { ++p; continue; }
                if (*p == '}') { ++p; break; }
                fail("obj");
            }
        } else if (c == '[') {
            v.t = Value::Arr; ++p; ws();
            if (p < e && *p == ']') { ++p; return v; }
            while (true) {
                v.a.push_back(val()); ws();
                if (*p == ',') { ++p; continue; }
                if (*p == ']') { ++p; break; }
                fail("arr");
            }
        } else if (c == '"') {
            v.t = Value::Str; v.s = str();
        } else if (c == 't') { v.t = Value::Bool; v.b = true; p += 4; }
        else if (c == 'f') { v.t = Value::Bool; v.b = false; p += 5; }
        else if (c == 'n') { v.t = Value::Null; p += 4; }
        else {
            char* end; v.t = Value::Num; v.n = strtod(p, &end);
            if (end == p) fail("num");
            p = end;
        }
        return v;
    }
    std::string str() {
        std::string r; ++p;
        while (p < e && *p != '"') {
            if (*p == '\\') {
                ++p;
                switch (*p) {
                    case 'n': r += '\n'; break; case 't': r += '\t'; break;
                    case 'r': r += '\r'; break; case 'b': r += '\b'; break; case 'f': r += '\f'; break;
                    case 'u': { // keep ascii only
                        unsigned cp = strtoul(std::string(p + 1, p + 5).c_str(), nullptr, 16);
                        if (cp < 0x80) r += (char)cp; else r += '?';
                        p += 4; break; }
                    default: r += *p;
                }
                ++p;
            } else r += *p++;
        }
        ++p; return r;
    }
};

inline Value parse(const std::string& s) { Parser ps(s); return ps.parse(); }
inline Value parseFile(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::stringstream ss; ss << f.rdbuf();
    return parse(ss.str());
}
// unwrap {"data": ...} / {"result": ...}
inline const Value& unwrap(const Value& v) {
    if (v.t == Value::Obj && !v.has("map") && !v.has("agents") && !v.has("days")) {
        if (v.has("data") && v["data"].t == Value::Obj) return v["data"];
        if (v.has("result") && v["result"].t == Value::Obj) return v["result"];
    }
    return v;
}

}  // namespace js
