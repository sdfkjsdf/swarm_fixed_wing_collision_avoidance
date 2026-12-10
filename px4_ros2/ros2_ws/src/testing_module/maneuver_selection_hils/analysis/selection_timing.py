"""Selection time diagnostics for recorded distributed flights."""

import numpy as np


def selection_timing_summary(intents, decisions, start_ns):
    """Compare first receipts for a common epoch using the recorder clock.

    A large spread can include clock error, scheduling and transport. The
    recorder cannot determine which cache entries a worker had at its deadline.
    """
    first_receipts = {}
    by_aircraft = []
    for vehicle, records in enumerate(intents):
        for received_ns, packet in records:
            if received_ns < start_ns:
                continue
            epoch = int(packet.selection_epoch)
            if epoch <= 0:
                continue
            arrivals = first_receipts.setdefault(epoch, {})
            arrivals[vehicle] = min(received_ns, arrivals.get(vehicle, received_ns))
        updates = decisions[vehicle]
        qualified = [t for t, msg in updates if msg.coordination_qualified]
        selected = [int(msg.local_selection_epoch) for _, msg in updates
                    if msg.coordination_qualified]
        timestamps = [int(getattr(msg, "recovery_timestamp_us", 0))
                      for _, msg in updates]
        repeated = sum(a > 0 and a == b for a, b in zip(timestamps, timestamps[1:]))
        by_aircraft.append({
            "vehicle_id": vehicle,
            "first_qualified_receipt_s": qualified[0] if qualified else None,
            "distinct_qualified_epochs": len(set(selected)),
            "repeated_decision_timestamps": repeated,
        })
    if not first_receipts:
        return {"available": False}
    spans = [(max(r.values()) - min(r.values())) * 1.0e-6
             for r in first_receipts.values() if len(r) == len(intents)]
    return {
        "available": True,
        "observed_epochs": len(first_receipts),
        "common_epochs": len(spans),
        "first_receipt_spread_ms_p95": float(np.percentile(spans, 95)) if spans else None,
        "common_epochs_over_250_ms": sum(span > 250.0 for span in spans),
        "all_aircraft_qualified": all(
            row["first_qualified_receipt_s"] is not None for row in by_aircraft),
        "by_aircraft": by_aircraft,
    }
