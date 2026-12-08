# Online common

Small helpers both online modules use. Nothing here knows about vehicles.

| File | Holds |
| --- | --- |
| `limits.py` | `clamp`, `band` (±fraction around a value) |
| `config.py` | `tunable(...)` field with its meaning; JSON override; tuning table for TUNING.md |
| `reader.py` | Read wanted columns from a cleaned ego csv; check columns are present and complete |

Tests run through the module tests (`tests/test_online_*.py`).
