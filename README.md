# Autonomous Mower Simulator - Stage 2

Drugi etap zawiera:

- **Boustrophedon Coverage Planning**
  - edycję obszaru koszenia,
  - generowanie ścieżki „wężykiem”,
  - wizualizację planowanej i wykonanej trasy.
- **Dynamiczne przeszkody**
  - dodawanie przeszkody myszką,
  - aktualizację Occupancy Grid,
  - lokalną replanację z użyciem A*.
- **Przygotowanie architektury pod kolejne funkcje**
  - `RobotStateMachine`,
  - `MissionManager`,
  - `CoveragePlanner`,
  - `LocalPlanner`,
  - warstwa `hardware/interfaces.py`.

## Sterowanie

- `E` – przełącz edycję obszaru koszenia.
- `LPM` – w trybie edycji dodaje wierzchołki obszaru, w normalnym trybie dodaje dynamiczną przeszkodę.
- `Enter` – zatwierdza obszar koszenia.
- `C` – start misji koszenia.
- `M` – włącz/wyłącz autonomię.
- `R` – reset Occupancy Grid.
- `Space` – zapis mapy do JSON.
- `Esc` – wyjście.

## Co jest gotowe pod kolejne iteracje

- model baterii,
- stacja dokująca,
- powrót do ładowania i wznowienie koszenia,
- czujnik deszczu i tryb bezpiecznego powrotu,
- pełna warstwa abstrakcji pod sprzęt:
  - `Lidar X4Pro`,
  - `GPS RTK LC29H`,
  - `BTS7960`,
  - enkodery,
  - bumpery,
  - czujnik deszczu,
  - przygotowanie pod późniejszą fuzję GPS + Lidar + enkodery (SLAM).

## Uruchomienie

```bash
pip install -r requirements.txt
python main.py
```
