[English](README.md) | **Polski**

![Symulowane ramię A1X przenosi kostkę, obok widać ramki na magistrali i kąty sześciu osi](docs/assets/banner.gif)

[![CI](https://github.com/hapole0n/a1x-mac-driver/actions/workflows/ci.yml/badge.svg)](https://github.com/hapole0n/a1x-mac-driver/actions/workflows/ci.yml)
[![Licencja: MIT](https://img.shields.io/badge/licencja-MIT-000080)](LICENSE)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-008080)](pyproject.toml)

> Ramieniem sterowano już z Maca. Ten sterownik, napisany od nowa, był na razie sprawdzany na symulowanym ramieniu, następne
> będzie uruchomienie na prawdziwym.

Galaxea A1X to ramię robota z sześcioma osiami i chwytakiem. Oprogramowanie producenta wymaga Ubuntu i ROS. Tutaj jest sterownik
w Pythonie dla macOS, który rozmawia z ramieniem bezpośrednio przez CAN FD, oraz symulowane ramię na wirtualnej magistrali, na którym
można go wypróbować. Kiedy w środku ruchu wyciągam kabel symulowanego ramienia, sterownik zatrzymuje się po **55 ms** i nic już nie
wysyła. Tak było w 60 próbach na 60.

![Przenoszenie kostki w symulacji: ramię bierze ją po jednej stronie i odstawia po drugiej](docs/assets/pick_and_place.gif)

Na filmie sterownik pracuje z symulowanym ramieniem i stamtąd pochodzą też wszystkie liczby na tej stronie. Ramię jest
narysowane z prostych brył, a położenie osi i masy są takie, jak podaje producent. Filmy w mp4 leżą w
[wydaniu](https://github.com/hapole0n/a1x-mac-driver/releases/tag/v0.1.0).

## Wyniki

| Zmierzone na symulowanym ramieniu | |
|---|---|
| Kabel wyciągnięty w 60 losowych chwilach ruchu z prędkością 29 stopni/s | sterownik zatrzymuje się najpóźniej po 55 ms, ramię przesuwa się jeszcze najwyżej o 1,07 stopnia, potem nie wychodzi żadna ramka |
| Puszczona spacja przy 29 stopniach/s | ramię stoi po 650 ms, 14 stopni dalej |
| Zablokowana oś, kolejno każda z sześciu | wykryta po 125 do 385 ms, potem sterownik zdejmuje obciążenie |
| Zgubione 40 % wszystkich ramek w obu kierunkach | ukończone 12 z 12 ruchów, przy 50 % 9 z 12 |
| 100 000 losowych celów podanych ostatniej kontroli przed magistralą | przeszło 23 232, żaden poza ograniczeniami |
| Przeniesienie kostki, 28 s | ramię nigdy nie jest dalej niż 1,4 stopnia od celu |
| Kinematyka prosta i MuJoCo, 40 położeń | różnica poniżej 0,000001 mm |
| Kinematyka odwrotna, 300 losowych położeń | rozwiązane 296, błąd poniżej 0,1 mm |

`python tools/measure.py` liczy je jeszcze raz i zapisuje [`results.json`](results.json).

## Co się dzieje po wyciągnięciu kabla

![Kabel jest wyciągnięty, po 55 ms okno podaje, że z ramienia nie przychodzą kąty, a po ponownym włożeniu nic się nie rusza](docs/assets/pulled_cable.gif)

Ramię podaje swoje kąty 200 razy na sekundę. Po 50 ms ciszy sterownik przerywa pracę: zamyka kontrolę ramek, przełącza magistralę
na sam odczyt i zapomina o ruchu. Sprawdza to co 5 ms, dlatego wychodzi 55 ms. Kiedy kabel wróci, nic nie rusza samo. Trzeba
wywołać `reset()` i włączyć ramię jeszcze raz, od położenia, w którym teraz stoi.

![Cel i ramię przy trzech powodach zatrzymania: puszczona spacja, wyciągnięty kabel, zablokowana oś](docs/assets/stops.png)

Na wykresie widać, po co jest kilka sposobów zatrzymania. Po puszczeniu spacji ramię zwalnia na zaplanowanej drodze. Zablokowanej
osi nie wolno pchać, więc sterownik cofa cel do miejsca, w którym oś naprawdę jest.

![Zgubione ramki: do 40 procent wszystkie ruchy się kończą, powyżej sterownik część z nich zatrzymuje](docs/assets/lost_frames.png)

## Jak to działa

![Warstwy sterownika: program, sterownik, trajektoria, kodowanie, kontrola ramek, magistrala, i to, co każda z nich sprawdza](docs/assets/layers.png)

Nasłuch nie wymaga żadnej zgody i nic nie wysyła. Żeby ramię się ruszyło, muszą być spełnione naraz trzy warunki: ktoś włączył je
z `i_understand_the_risk=True`, ramię potwierdziło w ramce stanu, że przyjmuje cele, a przycisk czuwania jest wciśnięty.

### Kontrola ramek, jedna część dokładniej

Tego ramienia nie da się ustawić tak, żeby ustępowało. Według [notatek osób, które je zmierzyły](docs/PROTOCOL.md) pomija ono
sztywność i moment podane w rozkazie i jedzie do zadanego kąta bez względu na to, co stoi na drodze. Jedna zła liczba wystarczy, żeby
komuś stała się krzywda. Dlatego ostatnia kontrola nie ufa reszcie mojego kodu. Dostaje gotowe bajty, odczytuje je z powrotem
i sprawdza:

1. Czy każda oś jest 3 stopnie od swoich ograniczeń, a końce palców co najmniej 3 cm nad stołem?
2. Czy krok od poprzedniej ramki mieści się w dozwolonej prędkości?
3. Czy cel jest mniej niż około 10 stopni od kąta, który podaje ramię?
4. Czy prędkość i moment są puste, a wzmocnienia takie jak zwykle?

Wystarczy jedno "nie", żeby ramka nie wyszła, a sterownik się zatrzymał. Trzech kodów, po których silniki puszczają, nie da się
w ogóle zapisać, bo ramię nie ma hamulców i by spadło.

Ramię w spoczynku nie spełnia punktu 1: J3 pokazuje 1,5 stopnia poza swoim ograniczeniem. Oś, która zaczyna poza zakresem,
może zostać na miejscu albo wrócić do środka, ale nie może wyjść dalej.

### Skąd wiadomo, jak wyglądają ramki

Producent ich nie publikuje. Identyfikatory i skale pochodzą z publicznych notatek pakietu
[`galaxeo`](https://github.com/machinekind/galaxeo-manipulators), którego autorzy zmierzyli je na swoich ramionach. Pakiet nie ma licencji,
więc wziąłem z niego fakty, bez kodu. W [`docs/PROTOCOL.md`](docs/PROTOCOL.md) (po angielsku) przy każdym fakcie jest napisane, czy pochodzi
od producenta, z notatek czy ode mnie.

## Co poszło nie tak i co zmieniłem

| Problem | Jak wyszedł | Teraz |
|---|---|---|
| Przy 29 stopniach/s kontrola odrzucała ramkę, zanim sterownik zauważył zablokowaną oś, więc komunikat był błędny | test z zablokowaną osią J6 | blokada jest rozpoznawana po 150 ms przy odchyłce 4,6 stopnia, a konfiguracja nie przyjmuje wartości, przy których kontrola byłaby pierwsza |
| W symulacji zablokowana oś jechała dalej z prędkością, którą miała | po zatrzymaniu moment zostawał na 50 Nm | oś staje od razu |
| Po obudzeniu zwolnionego ramienia kontrola odrzucała pierwsze położenie, bo ramię opadło 0,2 stopnia poniżej ograniczenia | test sekwencji budzenia | po sekwencji sesja zaczyna się od nowa, od bieżącego położenia |
| Podgląd pokazywał "ok" przy każdej osi, zanim przyszła pierwsza ramka stanu | odczyt ekranu `a1x monitor` | pokazuje "not reported yet" |

## Uruchomienie

```bash
git clone https://github.com/hapole0n/a1x-mac-driver && cd a1x-mac-driver
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest                       # 140 testów, poniżej dwóch minut
a1x sim                      # przenosi kostkę i wypisuje, co się dzieje
a1x sim --pull-cable 6       # to samo, po 6 s znika kabel
a1x monitor                  # kąty symulowanego ramienia
a1x move J1=20 J2=40         # trzymaj spację
a1x pose 0 90 -60 30 0 0     # gdzie są osie i końce palców
```

W Pythonie:

```python
from a1x.session import Session

with Session("sim") as arm:
    print(arm.listen())                                   # sześć kątów w stopniach
    arm.enable(i_understand_the_risk=True)
    arm.move([20, 40, -60, 20, 0, 0], hold=lambda: True)  # hold to przycisk czuwania
    arm.grip(1.0)
```

**Prawdziwe ramię.** Najpierw przeczytaj [`docs/FIRST_RUN.md`](docs/FIRST_RUN.md) (po angielsku). To plan pierwszej godziny, od multimetru
do jednej osi z prędkością 3 stopni/s, z drugą osobą przy wyłączniku zasilania. Potrzebny jest adapter CAN FD zgodny z PCAN-USB FD
i biblioteka PCBUSB projektu MacCAN. Adaptery candleLight nie działają, bo ich pakiet w Pythonie zna tylko klasyczny CAN.

```bash
a1x monitor --bus pcan:PCAN_USBBUS1                                   # nic nie wysyła
a1x move J1+=5 --speed 0.05 --bus pcan:PCAN_USBBUS1 --i-understand-the-risk
a1x report sessions/2027-01-05_170000 --notes "co widziałem"          # jeden plik zip z ramkami i liczbami
```

Nagrania są w formacie candump. `python tools/films.py` i `python tools/charts.py` rysują obrazki od nowa
(`pip install -e ".[assets]"`).

## Struktura

```
src/a1x/          protokół, kinematyka, trajektoria, kontrola ramek (limits), sterownik, magistrala, sesja, zapis, raport, cli
src/a1x/sim/      symulowane ramię, wspólny zegar, przenoszenie kostki
tests/            140 testów, wartości odniesienia z MuJoCo w tests/data
tools/            import URDF, pomiary, filmy, wykresy
docs/             źródła protokołu, plan pierwszego uruchomienia
```

## Ograniczenia

- Ten kod nie poruszył jeszcze prawdziwym ramieniem. Adapterów dla macOS też z nim nie próbowałem.
- Symulowane ramię ma masy prawdziwego, ale sztywność, tarcie, opóźnienia i reakcję na ciszę założyłem. Trzeba zmierzyć, jak
  daleko prawdziwe ramię pojedzie po wyciągnięciu kabla.
- Protokół znam z pomiarów innych osób. Inna wersja oprogramowania ramienia może się różnić. Sterownik ostrzega, gdy koniec ramki
  z kątami wygląda inaczej niż znany.
- Ramię nie wie, co stoi wokół niego. Sterownik sprawdza wysokość nad stołem, nie sprawdza zderzeń z przedmiotami ani z samym sobą.
- Terminal nie pokazuje, kiedy klawisz został puszczony. Spacja liczy się jako wciśnięta jeszcze do 0,2 s po ostatnim powtórzeniu
  i 0,6 s po pojedynczym naciśnięciu.
- To tylko program. Nie zastępuje wyłącznika w przewodzie zasilania.

## O projekcie

To część mojej pracy magisterskiej na Politechnice Lubelskiej, w której razem z Dmytro Verhelesem porównujemy sterowanie ramieniem
robota metodami VLM i VLA. Napisane w grudniu 2026.

Masy, długości i ograniczenia w `src/a1x/data/a1x_model.json` pochodzą z
[pliku URDF producenta](https://github.com/userguide-galaxea/robot_descriptions), którego pakiet podaje licencję BSD. Reszta jest na
[licencji MIT](LICENSE), a kroje pisma w `tools/style/fonts` na SIL Open Font License. Projekt nie jest związany z firmą Galaxea.

Oleh Kropyva, mail@kropyva.com
