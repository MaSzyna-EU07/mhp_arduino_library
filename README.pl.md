# Protokół sprzętowy MaSzyny v2 - biblioteka dla Arduino

Biblioteka klienta **MHPv2** (znanego też jako UART v2), czyli protokołu, którym symulator
[MaSzyna](https://github.com/MaSzyna-EU07/maszyna) rozmawia ze sprzętem zewnętrznym: pulpitami
maszynisty, panelami kontrolek, miernikami, panelami radia i kompletnymi kabinami symulatorowymi.

W przeciwieństwie do starego układu UART v1 nic nie jest tu przypisane na sztywno do przesunięcia w
bajtach. Kontroler mówi, jakie symbole go interesują, podając ich nazwy, symulator odsyła krótkie
uchwyty ważne w obrębie sesji i od tej chwili przez łącze jadą tylko te wartości, o które
poproszono.

Specyfikacja protokołu leży w repozytorium symulatora: `docs/hardware_protocol_v2_pl.txt` (polska)
oraz `docs/hardware_protocol_v2.txt` (angielska).

## Co biblioteka robi za Ciebie

* ramkowanie COBS z nagłówkiem chronionym CRC32C, więc ramka przekłamana albo odebrana w połowie zostaje odrzucona, a nie źle zinterpretowana
* całe powitanie: HELLO, WELCOME, rozwiązanie symboli, subskrypcje, snapshot początkowy, DEVICE_READY
* automatyczne wznawianie połączenia - wypnij kabel USB, wepnij z powrotem, wszystko rozwiąże się i zasubskrybuje samo
* pamięć podręczna stanu z jakością każdej wartości, więc miernik odróżni „brak danych" od „nie dotyczy tego pojazdu" i od prawdziwego zera
* komendy dyskretne z potwierdzeniem i ponawianiem, odporne na powtórne wykonanie
* nastawy ciągłe z własnymi numerami sekwencji, więc spóźniony pakiet nie cofnie nowszej pozycji
* pomoc przy wejściach: ustalenie stanu wyjściowego przełączników po połączeniu, wykrywanie zboczy, strefa nieczułości i ograniczanie częstotliwości dla wejść analogowych
* statystyki łącza odpowiadające temu, co symulator pokazuje w panelu diagnostycznym
* brak dynamicznej alokacji, brak wywołań blokujących, brak własnych timerów i przerwań

## Obsługiwane płytki

Wszystko, co ma `Stream` (sprzętowy port szeregowy) i kompilator C++11: Uno, Nano, Mega, Leonardo,
ESP32, ESP8266, RP2040, STM32, Teensy, SAMD. Na Uno biblioteka razem z niewielkim szkicem mieści się
w około 800 bajtach RAM przy dostrojonych limitach opisanych niżej; na Mega wartości domyślne są
wygodne.

## Instalacja

Skopiuj ten katalog do katalogu `libraries` Arduino albo dodaj go jako podmoduł i wskaż środowisku.
Następnie:

```cpp
#include <MHPv2.h>
```

## Strona symulatora

Dopisz do `eu07.ini` jeden wpis na każdy kontroler:

```
uart2 COM4 115200
```

Diagnostyka każdego łącza pojawia się w panelu diagnostycznym symulatora, w sekcji
**Hardware Protocol v2**.

## Szybki start

```cpp
#include <MHPv2.h>

MHPClient mhp(Serial1);

uint8_t stVelocity, cmdBrake, cmdHorn;

void setup()
{
    Serial1.begin(115200);

    stVelocity = mhp.subscribeState("state.velocity", MHP_PERIODIC_OR_CHANGE, 50, 0.2f);
    cmdBrake   = mhp.addCommand("command.trainbrakeset");
    cmdHorn    = mhp.addCommand("command.horn");

    mhp.begin("EU07 Main Desk", "cab.main");
}

void loop()
{
    mhp.poll();

    if (mhp.ready()) {
        mhp.control(cmdBrake, mhpScale(analogRead(A0), 0, 1023, 0.0f, 1.0f));
        mhp.button(cmdHorn, digitalRead(2) == LOW);
    }

    analogWrite(5, mhp.isValid(stVelocity)
        ? (int)mhpScale((long)mhp.getFloat(stVelocity), 0, 160, 0.0f, 255.0f)
        : 0);
}
```

`poll()` trzeba wołać tak często, jak się da; nigdy nie blokuje. Cała reszta jest opcjonalna.

## API

### Rejestracja symboli (przed `begin()`)

| Wywołanie | Znaczenie |
| --- | --- |
| `subscribeState(nazwa, tryb, okresMs, strefaNieczulosci)` | symbol stanu, który symulator ma nam przysyłać |
| `addState(nazwa)` | symbol stanu rozwiązany, ale niesubskrybowany |
| `addCommand(nazwa)` | symbol komendy dla `sendCommand()` i `setControl()` |

Wszystkie trzy zwracają identyfikator symbolu albo `MHP_INVALID_SYMBOL`, gdy tablica jest pełna.
Nazwy muszą pozostać ważne przez cały czas działania programu - normalnym przypadkiem są literały
napisowe.

Tryby subskrypcji: `MHP_PERIODIC`, `MHP_ON_CHANGE`, `MHP_PERIODIC_OR_CHANGE`. Strefa nieczułości
jest bezwzględna i wyrażona w jednostce symbolu, więc `0.01f` przy `state.pipe_pressure` oznacza
„powiadom mnie o zmianach od 0,01 bara wzwyż".

### Odczyt stanu

| Wywołanie | Znaczenie |
| --- | --- |
| `getFloat(sym)` / `getLong(sym)` / `getBool(sym)` | ostatnio odebrana wartość |
| `quality(sym)` | `MHP_QUALITY_VALID`, `STALE`, `UNAVAILABLE`, `INVALID`, `NOT_APPLICABLE` |
| `isValid(sym)` | jakość to VALID |
| `isApplicable(sym)` | symbol coś znaczy w bieżącym pojeździe |
| `value(sym)` | całe `MHPValue` (liczba, typ z łącza, jakość) |

Zanim wysterujesz miernik, sprawdź jakość. `state.hv_voltage` w spalinowozie przychodzi jako
`NOT_APPLICABLE`, a nie jako 0 V - zaparkuj wskazówkę, zamiast pokazywać zero.

### Sterowanie symulatorem

| Wywołanie | Znaczenie |
| --- | --- |
| `sendCommand(sym, akcja, p1, p2)` | komenda dyskretna, ponawiana aż do potwierdzenia |
| `sendCommandFast(sym, akcja, p1, p2)` | to samo bez potwierdzania |
| `setControl(sym, wartosc)` | nastawa ciągła, wysyłana natychmiast |
| `button(sym, wcisniety)` | PRESS/RELEASE tylko na zmianach, ze stanem wyjściowym po połączeniu |
| `button(symOn, symOff, stan)` | przełącznik dwupozycyjny sterujący dwiema różnymi komendami |
| `control(sym, wartosc, strefa, minOdstepMs)` | nastawa analogowa, wysyłana tylko przy realnym ruchu |

Akcje to `MHP_PRESS`, `MHP_RELEASE`, `MHP_REPEAT`.

`button()` celowo nic nie robi przy pierwszym wywołaniu po połączeniu: pozycja, w której akurat stoi
przełącznik w chwili podłączenia pulpitu, jest stanem wyjściowym, a nie zdarzeniem. To właśnie
sprawia, że syrena nie zatrąbi, gdy ktoś wepnie USB z wciśniętym przyciskiem.

Wartości spoza zakresu zadeklarowanego przez symulator są odrzucane z kodem `OUT_OF_RANGE`, a nie
przycinane, a informacja o odrzuceniu trafia do zwrotki `onError`.

### Łącze

| Wywołanie | Znaczenie |
| --- | --- |
| `connected()` / `ready()` | sesja nawiązana / wysłano DEVICE_READY |
| `linkState()` | `MHP_LINK_HELLO`, `RESOLVING`, `SUBSCRIBING`, `READY` |
| `sessionId()`, `frameSize()` | bieżąca sesja |
| `silenceMs()` | milisekundy od ostatniej poprawnej ramki |
| `statistics()` | ramki, błędy CRC i ramkowania, NACK-i, retransmisje, sesje, czas obiegu |
| `sendDiagnostics(...)` | napięcie zasilania, temperatura, przepełnienia - widoczne w panelu diagnostycznym symulatora |
| `querySymbol(sym)` | pytanie o jednostkę i zakres, odpowiedź przez `onSymbolInfo` |

Użyj `silenceMs()` jako watchdoga wyjść: około dwóch sekund bez ramki oznacza, że łącze padło, a
mierniki i lampki powinny przejść w zdefiniowany stan bezpieczny.

### Zwrotki

`onState`, `onReady`, `onDisconnect`, `onError`, `onSymbolInfo`, `onContextChange`. Wszystkie są
opcjonalne; większości paneli wystarczy sama pamięć podręczna stanu. `onContextChange` odpala się,
gdy gracz zmieni pojazd - wtedy uniwersalny panel może chcieć ponownie odczytać metadane symboli.

## Pamięć i strojenie

Zdefiniuj przed dołączeniem biblioteki albo jako flagi kompilacji:

| Makro | Domyślnie | Znaczenie |
| --- | --- | --- |
| `MHP_MAX_SYMBOLS` | 16 | ile symboli można zarejestrować |
| `MHP_FRAME_SIZE` | 192 | bufor odbiorczy i nadawczy oraz rozmiar ramki ogłaszany w HELLO |
| `MHP_MAX_PENDING` | 4 | ile komend może naraz czekać na potwierdzenie |

Zmierzone kompilatorem avr-gcc 7.3 na niewielkim, ale kompletnym szkicu (trzy symbole, nastawy i
lampki):

| Płytka | Ustawienia | Flash | RAM |
| --- | --- | --- | --- |
| Uno / Nano (atmega328p) | `-DMHP_FRAME_SIZE=96 -DMHP_MAX_SYMBOLS=8` | 13,7 kB | 798 B |
| Mega (atmega2560) | domyślne | 13,9 kB | 1214 B |

Symulator negocjuje rozmiar ramki w dół, do tego, o co poprosi urządzenie, więc mały bufor kosztuje
tylko kilka dodatkowych wiadomości podczas rozwiązywania symboli.

## Uwagi o łączu

* Jedno połączenie szeregowe to jeden kontroler i jedna sesja. Każdy kontroler dostaje własny wpis `uart2`.
* 115200 bodów w zupełności wystarczy małemu panelowi; 1000000 pasuje do pełnego pulpitu.
* Nastawy analogowe wysyłaj z częstotliwością 20-50 Hz, a przyciski zdarzeniowo. Wartości niezmienionych nie należy wysyłać wcale - `control()` i `button()` już o to dbają.
* W konfiguracji przechowuj **nazwy** symboli, nigdy uchwytów. Uchwyty żyją tylko tak długo jak sesja.

## Przykłady

| Szkic | Co pokazuje |
| --- | --- |
| `MinimalDesk` | najmniejszy sensowny kontroler: jedna dźwignia, jeden przycisk, jedna lampka |
| `IndicatorPanel` | panel tylko odbiorczy z miernikami PWM, obsługą jakości i watchdogiem wyjść |
| `DrivingDesk` | pełny pulpit: nastawnik, hamulce, nawrotnik, przełączniki, lampki, diagnostyka urządzenia |
| `LinkDiagnostics` | wypisuje stan łącza, liczniki i czas obiegu na port USB |

## Licencja

Mozilla Public License 2.0, tak jak symulator.
