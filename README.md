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
