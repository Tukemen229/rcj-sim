// Arduino の String の代役。中身は std::string で、実機のプログラムがよく使うものだけを用意してある
#pragma once
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <string>

// F("文字") の型。本物はフラッシュメモリに置いた文字を表すが、代役ではふつうの文字と同じ
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

class String {
public:
    String(const char* s = "") : s_(s ? s : "") {}
    String(const __FlashStringHelper* s) : String(reinterpret_cast<const char*>(s)) {}
    String(char c) : s_(1, c) {}
    String(unsigned char v, int base = 10) : s_(number(v, false, base)) {}
    String(int v, int base = 10) : String((long long)v, base) {}
    String(unsigned v, int base = 10) : String((unsigned long long)v, base) {}
    String(long v, int base = 10) : String((long long)v, base) {}
    String(unsigned long v, int base = 10) : String((unsigned long long)v, base) {}
    String(long long v, int base = 10)
        : s_(number(v < 0 ? 0ULL - (unsigned long long)v : (unsigned long long)v, v < 0, base)) {}
    String(unsigned long long v, int base = 10) : s_(number(v, false, base)) {}
    String(float v, int digits = 2) : String((double)v, digits) {}
    String(double v, int digits = 2) {
        char buf[400];
        std::snprintf(buf, sizeof buf, "%.*f", std::clamp(digits, 0, 20), v);
        s_ = buf;
    }

    unsigned length() const { return (unsigned)s_.size(); }
    const char* c_str() const { return s_.c_str(); }
    bool reserve(unsigned n) { s_.reserve(n); return true; }
    explicit operator bool() const { return true; }

    template <class T> String& operator+=(const T& v) { s_ += String(v).s_; return *this; }
    template <class T> String& concat(const T& v) { return *this += v; }
    template <class T> friend String operator+(String a, const T& b) { return a += b; }
    friend String operator+(const char* a, const String& b) { return String(a) += b; }

    friend bool operator==(const String& a, const String& b) { return a.s_ == b.s_; }
    friend bool operator!=(const String& a, const String& b) { return a.s_ != b.s_; }
    friend bool operator<(const String& a, const String& b) { return a.s_ < b.s_; }
    friend bool operator>(const String& a, const String& b) { return b < a; }
    bool equals(const String& o) const { return s_ == o.s_; }
    bool equalsIgnoreCase(String o) const {
        String a = *this;
        a.toLowerCase();
        o.toLowerCase();
        return a == o;
    }
    int compareTo(const String& o) const { return s_.compare(o.s_); }
    bool startsWith(const String& p) const { return s_.compare(0, p.s_.size(), p.s_) == 0; }
    bool endsWith(const String& p) const {
        return s_.size() >= p.s_.size() && s_.compare(s_.size() - p.s_.size(), p.s_.size(), p.s_) == 0;
    }

    char charAt(unsigned i) const { return i < s_.size() ? s_[i] : 0; }
    void setCharAt(unsigned i, char c) { if (i < s_.size()) s_[i] = c; }
    char operator[](unsigned i) const { return charAt(i); }
    char& operator[](unsigned i) {
        static char dummy;
        return i < s_.size() ? s_[i] : (dummy = 0);
    }
    void toCharArray(char* buf, unsigned size, unsigned from = 0) const {
        if (size) std::snprintf(buf, size, "%s", substring(from).c_str());
    }

    // 見つからなければ -1
    int indexOf(char c, unsigned from = 0) const { return (int)s_.find(c, from); }
    int indexOf(const String& t, unsigned from = 0) const { return (int)s_.find(t.s_, from); }
    int lastIndexOf(char c) const { return (int)s_.rfind(c); }
    int lastIndexOf(const String& t) const { return (int)s_.rfind(t.s_); }
    String substring(unsigned from) const { return substring(from, length()); }
    String substring(unsigned from, unsigned to) const {
        if (from > to) std::swap(from, to);
        String r;
        if (from < s_.size()) r.s_ = s_.substr(from, to - from);
        return r;
    }

    String& replace(const String& from, const String& to) {
        if (from.s_.empty()) return *this;
        for (size_t i = 0; (i = s_.find(from.s_, i)) != std::string::npos; i += to.s_.size()) s_.replace(i, from.s_.size(), to.s_);
        return *this;
    }
    String& replace(char from, char to) { std::replace(s_.begin(), s_.end(), from, to); return *this; }
    String& remove(unsigned from, unsigned count = ~0u) { if (from < s_.size()) s_.erase(from, count); return *this; }
    String& toLowerCase() { for (char& c : s_) c = (char)std::tolower((unsigned char)c); return *this; }
    String& toUpperCase() { for (char& c : s_) c = (char)std::toupper((unsigned char)c); return *this; }
    String& trim() {
        auto space = [](char c) { return std::isspace((unsigned char)c) != 0; };
        while (!s_.empty() && space(s_.back())) s_.pop_back();
        s_.erase(s_.begin(), std::find_if_not(s_.begin(), s_.end(), space));
        return *this;
    }

    // 数でなければ 0
    long toInt() const { return std::strtol(s_.c_str(), nullptr, 10); }
    float toFloat() const { return std::strtof(s_.c_str(), nullptr); }

private:
    static std::string number(unsigned long long v, bool minus, int base) {
        if (base < 2 || base > 36) base = 10;
        std::string r;
        do r.insert(r.begin(), "0123456789abcdefghijklmnopqrstuvwxyz"[v % base]);
        while (v /= base);
        return minus ? "-" + r : r;
    }
    std::string s_;
};
