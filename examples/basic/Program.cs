using System;
using System.Runtime.CompilerServices;
using Pricing.Interop;
using Pricing.Models;

// Zero manual build steps — `dotnet run` invoked `ftlc-plugins -shared` automatically!
Native.VerifyImportedLayouts();

Quote[] batch =
[
    new Quote { Side = Side.Buy,  Price = 101.50, Id = 1001, Qty = 10, Flags = 1 },
    new Quote { Side = Side.Sell, Price = 102.25, Id = 1002, Qty = 4,  Flags = 0 },
    new Quote { Side = Side.Buy,  Price = 100.75, Id = 1003, Qty = 6,  Flags = 1 },
];

using var engine = new QuoteEngine();
engine.SetLabel("NVDA");
engine.AddQuotes(batch);

BookSummary s = engine.Summarize();
Console.WriteLine($"One-command `dotnet run` via FTLC -shared:");
Console.WriteLine($"  count={engine.Count()} net={engine.TotalNotional():F2} buy={s.notional_buy:F2} sell={s.notional_sell:F2} qty={s.total_qty} imb={Native.NetImbalance(in s):F2} sizeof(Quote)={Unsafe.SizeOf<Quote>()}");

Native.ApplyDiscount(batch, 0.90);
engine.Clear();
engine.AddQuotes(batch);
Console.WriteLine($"  after 10% in-place Span discount: net={engine.TotalNotional():F2}");
