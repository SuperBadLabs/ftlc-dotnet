// Negative test: catches bool, std::string, bit-fields, references, AND non-blittable callbacks!

#include <cstdint>
#include <string>

struct [[dotnet::interop]] BrokenOrder {
    std::int64_t id;
    bool active;          // BUG 1: C++ bool (1B) vs C# Win32 BOOL (4B)
    std::string symbol;   // BUG 2: non-blittable C++ std::string
    unsigned flags : 3;   // BUG 3: bit-field
};

extern "C" {

[[dotnet::interop("pricing")]] bool check_order(const BrokenOrder& o) {  // BUG 4 & 5: bool return + ref
    return o.active;
}

[[dotnet::interop("pricing")]] void notify_bad(void (*cb)(std::int64_t, bool)) {  // BUG 6: bool in callback!
    (void)cb;
}

}

int main() { return 0; }
