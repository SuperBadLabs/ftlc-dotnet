// Zero-boilerplate C++23 native library compiled DIRECTLY by `ftlc-plugins -shared` during `dotnet run`!
// No g++, no CMake, no hand-written headers, no main(), no manual trampolines!

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

__import("SharedModels.cs");

struct [[dotnet::interop]] [[dotnet::namespace("Pricing.Interop")]] [[dotnet::library("pricing")]] BookSummary {
    double notional_buy;
    double notional_sell;
    std::int32_t total_qty;
    std::int32_t order_count;
};

class [[dotnet::handle]] QuoteEngine {
    std::string label_ = "default";
    std::vector<Quote> quotes_;

public:
    QuoteEngine() = default;

    void set_label(const char* name) { label_ = name ? name : ""; }
    void add_quote(const Quote* q) { quotes_.push_back(*q); }
    void add_quotes(const Quote* quotes, std::int32_t count) { quotes_.insert(quotes_.end(), quotes, quotes + count); }
    std::int32_t count() const { return static_cast<std::int32_t>(quotes_.size()); }
    void clear() { quotes_.clear(); }

    double total_notional() const {
        double sum = 0.0;
        for (const Quote& q : quotes_)
            sum += q.Price * (q.Side == Side::Buy ? double(q.Qty) : -double(q.Qty));
        return sum;
    }

    BookSummary summarize() const {
        BookSummary out{};
        out.order_count = static_cast<std::int32_t>(quotes_.size());
        for (const Quote& q : quotes_) {
            double n = q.Price * double(q.Qty);
            if (q.Side == Side::Buy) out.notional_buy += n;
            else out.notional_sell += n;
            out.total_qty += q.Qty;
        }
        return out;
    }
};

extern "C" {

[[dotnet::interop]] void apply_discount(Quote* quotes, std::int32_t count, double factor) {
    for (std::int32_t i = 0; i < count; ++i) quotes[i].Price *= factor;
}

[[dotnet::interop]] double net_imbalance(const BookSummary* summary) {
    return summary->notional_buy - summary->notional_sell;
}

}
