<h2>Treść zadania</h2>
1. Napisać w skrypcie Matlabowym/Pythonowym symulację obiektu poruszającego się w trzech fazach. Pierwsza faza trwa 30 sekund i jest to ruch jednostajny ze stałą prędkością 30 km/h. Druga faza to ruch po okręgu o promieniu 500 metrów w czasie 60 sekund (prędkość pozostaje ta sama). Trzecia faza to ruch jednostajnie przyspieszony (przyspieszenie od 30 km/h do 100 km/h w czasie 10 sekund)  
2. Wygenerować w oparciu o model poruszającego się obiektu wektor pomiarów względem radaru.  
3. Zaimplementować estymator minimalizujący błąd.  
4. Wygenerować wykresy przedstawiające składowe wektora stanu obiektu w czasie.  
5. Wyciągnąć wnioski z wykresów (dyskusja).  
     
   Założenia:   
* rozważamy tylko płaszczyznę 2D  
* przyjąć gaussowski szum pomiarowy z odchyleniem standardowym dla odległości (2 metry), azymutu (3 stopnie)  
* dane pomiarowe są odbierane w regularnych odstępach czasu 60 ms  
* otrzymywane dane pomiarowe to dystans od obiektu oraz azymut


Rysunek do zadania:
![image](TaskImg.png)


<h2>Rozwiązanie z opisem</h2>
<h4>1. Symuacja ruchu obiektu</h4>
Implementacja poruszającego się obiektu zawarta jest w ramach klasy MovingObject w pliku **main.py**. Wszystkie obliczenia przeprowadzono w jednoskach układu SI

Stan obiektu opisuje kolejno 6 zmiennych:
1. pozycja X [m]
2. pozycja Y [m]
3. szybkość (skalar) [m/s]
4. przyspieszenie liniowe (skalar) [m/s^2]
5. orientacja [rad]
6. prędkość kątowa [rad/s]

Zestaw powyższych zmiennych zdaje się być wystarczający, aby w uproszczeniu symulować ruch obiektu opisany w ramach zadania. Taki model ograniczony jest natomiast przez dokładność numeryczną obliczeń - w trakcie ruchu po okręgu, położenie jest wyliczane na podstawie szybkości i prędkości kątowej: <br>
      x<sub>n</sub> = x<sub>n-1</sub> + cos(alpha<sub>n-1</sub>) * dt <br>
      y<sub>n</sub> = y<sub>n-1</sub> + sin(alpha<sub>n-1</sub>) * dt <br>
      alpha<sub>n</sub> = alpha<sub>n-1</sub> + omega<sub>n-1</sub> <br>

<h4>2. Wektor pomiarów względem radaru</h4>
Przykładowy zestaw danych został umieszczony w pliku CSV SimData/radar_measurements.csv

Tak wygląda wizualizacja pomiarów, po przekształceniu ich do odpowiedniego układu współrzędnych:
![image](Plots/OneRadar/measurements_and_real.png)

<h4>3. Estymator</h4>
W celu estymaty bierzącego stanu obiektu zastosowałem Rozszerzony Filtr Kalmana. Uznałem, że w tym przypadku znajdzie on swoje zastosowanie, ponieważ ruch obiektu da się opisać łatwym modelem dynamicznym.

Ważne uproszczenie - zadanie zakłada wykorzystanie jednego radaru, więc wszystkie obliczenia zakładają pozycję radaru w punkcie [0, 0].

Stan wewnętrzny opisuje kolejno 6 zmiennych:
1. x - pozycja X [m]
2. y - pozycja Y [m]
3. v - szybkość (skalar) [m/s]
4. a - przyspieszenie liniowe (skalar) [m/s^2]
5. alpha - orientacja [rad]
6. omega - prędkość kątowa [rad/s]

Model dynamiczny opisuje zestaw poniższych funkcji:

x<sub>n</sub> = x<sub>n-1</sub> + v * cos(alpha<sub>n-1</sub>) * T
y<sub>n</sub> = y<sub>n-1</sub> + v * sin(alpha<sub>n-1</sub>) * T
v<sub>n</sub> = v<sub>n-1</sub> + a<sub>n-1</sub> * T
a<sub>n</sub> = a<sub>n-1</sub>
alpha<sub>n</sub> = alpha<sub>n-1</sub> + omega<sub>n-1</sub> * T
omega<sub>n</sub> = omega<sub>n-1</sub>
T - okres próbkowania

Warto zauważyć, że model zakłada dwie stałe wartości - przyspieszenie oraz prędkość kątową. Uznałem, że na potrzeby tego zadania zbędne jest zawieranie kolejnych pochodnych, ponieważ prawdopodobnie to i tak nie zwiększyłoby dokładności algorytmu.

Kolejną ważną funkcją jest funkcja konwertująca estymowany stan obiektu na uzyskany pomiar.

Wektor pomiaru: z = [R, alpha] = [sqrt(x^2 + y^2), atan(y/x)],
gdzie R to odległość obiektu od radaru oraz aplha to azymut.

<h4>4. Zestawienie estymaty ze stanem rzeczywistym</h4>
W celu oceny wyników dobrałem dwa przypadki, w których algorytm wypada lepiej i gorzej. Dane symulacji oraz wykresy znajdują się w katalogach BadCase/ oraz GoodCase/

Poniżej znajdują się przebiegi z "dobrego" przypadku:

Wizualizacja estymaty położenia na tle prawdziwej pozycji i odczytów z radaru, po konwersji do odpowieniego układu współrzędnych:
![image](GoodCase/Plots/tracking_results.png)

Zestawienie przebiegu składowych wektora stanu w czasie:
![image](GoodCase/Plots/states_compared.png)

Co ciekawe, algorytm uznał, że obiekt jest obrócony o 180 stopni i się porusza do tyłu ;)

Wyniki po "obróceniu" obiektu:
![image](GoodCase/Plots/states_compared_adjusted.png)



<h4>6* Dwa radary</h4>
Filtr Kalmana, oprócz możliwości estymaty niemierzalnych wielkości, ma jedną kluczową zaletę: jest w stanie korzystać z informacji pochodzących z różnych źródeł jednocześnie.

W omawianym przypadku, jeden radar o ograniczonej dokładności skutkuje adekwatnej jakości estymatą.

W trakcie analizy, warto zauważyć jak wygląda rozkład losowy punktów pomiarowych - w tym przypadku pomiaru nieruchomego obiektu będą rozrzucone tworząc figurę przypominającą fragment pierścienia o promieniu R i grubości wraz z rozpiętością kątową zdefiniowanych przez dokładność pomiaru wyrażonych w postaci odchyleń standardowych.

Najłatwiej przedstawić to przy pomocy symulacji. Poniższa grafika przedstawia dwie chmury punktów otrzymanych przy pomocy radarów, oraz chmurę punktów, z których każdy jest estymatą pozycji opartej o parę pomiarów: E[i] = Estimate(R_1[i], R_2[i])
![image](Plots/fusedTwoRadars.png)
Warto dodać, iż uwzlęgnienie w obliczeniach każdego kolejnego radaru skutkuje liniowym przyrostem złożoności obliczeniowej całości algorytmu, więc nie powinno to stanowić problemu.

<h5>Symulacja i wyniki estymaty</h5>
Do symulacji dodałem drugi radar o takich samych parametrach, natomiast co jest kluczowe, znajduje się on w innej pozycji [1000, 0].

Sama implementacja Rozszerzonego Filtru Kalmana musiała ulec zmianie - wzory, tzn model pomiaru zakładał, że radar znajduje się w punkcie [0, 0]. Aby poszerzyć możliwości filtra, a jednocześnie uprościć jego konstrukcję, założyłem, że wektor pomiaru (z) oraz towarzysząca mu macierz kowariancji (R), są już odpowiednio przekonwertowane na wejściu do filtra.
z = [x, y] R = [covXX, 0, 0, covYY]
Konwersja oraz linearyzacja przekształcenia h(x) odbywa się poza filtrem (patrz klasa Radar, metody getAbsolute*)

<h5>Wyniki</h5>
Na wykresie naniesiono pozycje radarów oraz chmury ich punktów pomiarowych:

![image](Plots/TwoRadars/tracking_results.png)

Jak widać, estymata uległa znacznej poprawie. Na korzyść wypada tutaj nie tylko szybkość stabilizacji algorytmu po inicjalizacji, jak i ogólna poprawność estymaty w trakcie przebiegu.

![image](Plots/TwoRadars/states_compared.png)