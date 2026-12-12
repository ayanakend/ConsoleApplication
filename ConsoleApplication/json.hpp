#pragma once

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mj {

// Значение JSON; обращение к отсутствующему полю value["поле"] возвращает пустое значение.
struct Value {
    enum Type { Null, Number, String, Array, Object };
    Type type = Null;
    double n = 0.0;
    std::string s;
    std::vector<Value> a;
    std::map<std::string, Value> o;

    const Value& operator[](const std::string& key) const {
        static const Value empty;
        auto it = o.find(key);
        return (type == Object && it != o.end()) ? it->second : empty;
    }
    double num(double def) const { return type == Number ? n : def; }
    std::string str(const std::string& def) const { return type == String ? s : def; }
    // Элемент числового массива с номером i
    double at(size_t i, double def) const { return (type == Array && i < a.size()) ? a[i].num(def) : def; }
};

// Рекурсивный разборщик JSON.
class Parser {
public:
    explicit Parser(const std::string& text) : t(text) {}

    Value parse() {
        Value v = value();
        skip();
        if (p != t.size()) fail("unexpected characters after JSON");
        return v;
    }

private:
    const std::string& t;
    size_t p = 0;

    void skip() {
        while (p < t.size() && std::isspace(static_cast<unsigned char>(t[p]))) ++p;
    }
    void fail(const std::string& msg) const {
        throw std::runtime_error(msg + " (position " + std::to_string(p) + ")");
    }
    void expect(char c) {
        skip();
        if (p >= t.size() || t[p] != c) fail(std::string("expected '") + c + "'");
        ++p;
    }

    Value value() {
        skip();
        if (p >= t.size()) fail("unexpected end of file");
        if (t[p] == '{') return object();
        if (t[p] == '[') return array();
        Value v;
        if (t[p] == '"') {
            v.type = Value::String;
            v.s = text();
        } else {
            const char* start = t.c_str() + p;
            char* end = nullptr;
            v.n = std::strtod(start, &end);
            if (end == start) fail("number expected");
            v.type = Value::Number;
            p += static_cast<size_t>(end - start);
        }
        return v;
    }

    std::string text() {
        expect('"');
        std::string r;
        while (p < t.size() && t[p] != '"') {
            if (t[p] == '\\' && p + 1 < t.size()) ++p;
            r += t[p++];
        }
        if (p >= t.size()) fail("string is not closed");
        ++p;
        return r;
    }

    Value array() {
        expect('[');
        Value v;
        v.type = Value::Array;
        skip();
        if (p < t.size() && t[p] == ']') {
            ++p;
            return v;
        }
        do v.a.push_back(value());
        while (next(','));
        expect(']');
        return v;
    }

    Value object() {
        expect('{');
        Value v;
        v.type = Value::Object;
        skip();
        if (p < t.size() && t[p] == '}') {
            ++p;
            return v;
        }
        do {
            skip();
            std::string key = text();
            expect(':');
            v.o[key] = value();
        } while (next(','));
        expect('}');
        return v;
    }

    // Пропускает символ c, если он следующий
    bool next(char c) {
        skip();
        if (p < t.size() && t[p] == c) {
            ++p;
            return true;
        }
        return false;
    }
};

// Читает и разбирает JSON-файл; при ошибке заполняет err.
inline bool parseFile(const std::string& filename, Value& out, std::string& err) {
    std::ifstream f(filename, std::ios::binary);
    if (!f.is_open()) {
        err = "cannot open " + filename;
        return false;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    std::string text = ss.str();
    if (text.compare(0, 3, "\xEF\xBB\xBF") == 0) text.erase(0, 3);  
    try {
        out = Parser(text).parse();
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    }
    return true;
}

}  
