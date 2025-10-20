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


<!-- ROZWIĄZANIE -->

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

Zestaw powyższych zmiennych zdaje się być wystarczający, aby w uproszczeniu symulować ruch obiektu opisany w ramach zadania. Taki model ograniczony jest natomiast przez dokładność numeryczną obliczeń - w trakcie ruchu po okręgu, położenie jest wyliczane na podstawie szybkości i prędkości kątowej:
      x<sub>n</sub> = x<sub>n-1</sub> + cos(alpha<sub>n-1</sub>) * dt
      y<sub>n</sub> = y<sub>n-1</sub> + sin(alpha<sub>n-1</sub>) * dt
      alpha<sub>n</sub> = alpha<sub>n-1</sub> + omega<sub>n-1</sub>

<h4>2. Wektor pomiarów względem radaru</h4>
Zestaw danych został umieszczony w pliku CSV radar_measurements.csv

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

Wektor pomiaru: z = [R, alpha] 
\vec{z} = \begin{bmatrix} R \\\ alpha \end{bmatrix},
gdzie R to odległość obiektu od radaru oraz aplha to azymut.
