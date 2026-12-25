# Spiegazione del Problema di Ottimizzazione nella Calibrazione LiDAR-Camera

Questo documento spiega in modo semplice e intuitivo la matematica e la logica dietro l'algoritmo di calibrazione estrinseca del modulo. È pensato per supportarti nella tua presentazione di tesi, fornendoti una spiegazione chiara ("in parole povere") e preparandoti alle possibili domande dei professori.

---

## 1. Il Problema in Parole Povere: Cosa stiamo cercando di fare?

Immagina di avere due sensori montati sulla vettura (Formula Student):
1. Un **LiDAR** che vede il mondo come una nuvola di punti 3D (dove si trovano gli oggetti nello spazio).
2. Una **Telecamera** che vede il mondo come un'immagine 2D di pixel.

Per "fondere" questi dati (es. colorare i punti del LiDAR o sapere a che distanza si trova un cono visto in foto), dobbiamo conoscere la **relazione spaziale** esatta tra di loro. Questa relazione è definita dai **parametri estrinseci**:
* **Rotazione ($R$):** Come è orientata la telecamera rispetto al LiDAR.
* **Traslazione ($t$):** La distanza fisica ($x, y, z$) tra i centri dei due sensori.

Insieme, formano una matrice di trasformazione $T$:
$$T = \begin{bmatrix} R & t \\ 0 & 1 \end{bmatrix}$$

Il nostro obiettivo è trovare la $R$ e la $t$ migliori possibili usando una serie di "scatti" (frame) in cui entrambi i sensori vedono una **scacchiera di calibrazione**.

---

## 2. La Formulazione Matematica: I Dati del Problema

Per risolvere un problema di ottimizzazione, dobbiamo definire cosa è **noto**, cosa dobbiamo **trovare** (le incognite) e come definiamo l'**errore** da minimizzare.

### A. Cosa conosciamo (Input)
Per ogni scatto (frame) $f$:
* **Corner 2D nell'immagine ($u, v$):** Rilevati tramite algoritmi di computer vision sulla foto della scacchiera.
* **Geometria 3D della scacchiera dal LiDAR:** Il LiDAR individua il piano della scacchiera e ne calcola il centro 3D nominale, la normale al piano, e gli assi locali ($ex, ey$). Da questi possiamo ricostruire la posizione teorica 3D di ciascun angolo della scacchiera.

### B. Cosa vogliamo trovare (Incognite / Parametri da Ottimizzare)
1. **Parametri globali (quelli che ci interessano alla fine):**
   * La **Rotazione globale** ($R$): rappresentata in forma Angolo-Asse (3 parametri).
   * La **Traslazione globale** ($t$): il vettore di spostamento 3D (3 parametri).
2. **Parametri locali per ogni singolo frame (Parametri di Posa della Scacchiera):**
   * Per ciascun frame $f$, l'ottimizzatore stima quattro piccoli aggiustamenti ($dx, dy, dz, da$) sulla posa della scacchiera rilevata dal LiDAR. Questo serve a compensare il rumore di misura del LiDAR.

---

## 3. I Tre Elementi della Funzione di Costo (La Matematica Semplicemente)

L'ottimizzatore risolve il problema minimizzando una **Funzione di Costo** (cost function), che misura quanto la nostra stima attuale "sbaglia". La nostra funzione di costo è composta da tre parti:

```mermaid
flowchart TD
    Cost["Funzione di Costo Totale (da minimizzare)"] --> E_rep["1. Errore di Riproiezione (Huber Loss)"]
    Cost --> E_reg["2. Regolarizzazione degli Offset (L2)"]
    Cost --> E_hor["3. Vincolo dell'Orizzonte (debole)"]
    
    E_rep --> |Obiettivo| Obj1["Allineare pixel reali e punti 3D proiettati"]
    E_reg --> |Obiettivo| Obj2["Non permettere alla scacchiera di muoversi troppo"]
    E_hor --> |Obiettivo| Obj3["Decidere rollio e beccheggio solo dove i dati non bastano"]
```

### 1. L'Errore di Riproiezione (Reprojection Error)
È il cuore della calibrazione. Per ogni angolo della scacchiera in ogni frame:
1. Prendiamo il punto 3D teorico della scacchiera nel sistema del LiDAR (corretto con i piccoli offset locali $dx, dy, dz, da$).
2. Lo trasformiamo nel sistema di coordinate della telecamera usando la stima corrente di $R$ e $t$:
   $$P_{\text{camera}} = R \cdot P_{\text{LiDAR}} + t$$
3. Proiettiamo questo punto 3D nell'immagine 2D (pixel) usando la matrice intrinseca della camera $K$ e correggendo le distorsioni della lente ($D$). Otteniamo un pixel calcolato $(\hat{u}, \hat{v})$.
4. Calcoliamo la distanza (in pixel) tra il pixel calcolato $(\hat{u}, \hat{v})$ e quello realmente visto $(u, v)$:
   $$\text{Residuo} = \begin{bmatrix} \hat{u} - u \\ \hat{v} - v \end{bmatrix}$$

L'ottimizzatore cerca di ridurre a zero questa distanza per tutti i punti di tutti i frame.

### 2. Regolarizzazione degli Offset (Offset Regularization)
Se lasciassimo l'ottimizzatore libero di modificare i parametri della scacchiera ($dx, dy, dz, da$) senza limiti, esso "barerebbe" muovendo virtualmente la scacchiera in posizioni assurde pur di far quadrare i pixel. 
Per evitare questo, aggiungiamo una penale (regolarizzazione): **più gli offset locali si allontanano da zero, più la funzione di costo aumenta**. In questo modo, forziamo l'ottimizzatore a fidarsi della misura iniziale del LiDAR, concedendo solo piccolissime correzioni (limitate via codice a $\pm 30\text{ cm}$ per il piano, $\pm 15\text{ cm}$ in profondità e $\pm 15^{\circ}$ in rotazione).

### 3. Vincolo dell'Orizzonte (Horizon Constraint)
Questo termine usa una **conoscenza a priori fisica**:
sappiamo che sia il LiDAR che la telecamera sono montati quasi "dritti" sulla macchina. Di conseguenza:
* L'asse $Z$ del LiDAR punta verso l'alto.
* L'asse $Y$ della telecamera (in convenzione OpenCV) punta verso il basso.

L'ottimizzatore penalizza le rotazioni $R$ in cui l'asse $Z$ del LiDAR proiettato non si allinea perfettamente con l'asse $-Y$ della telecamera. Il peso (`horizon_weight`, 100) è **volutamente basso**: il vincolo decide **rollio** e **beccheggio** solo quando i dati non li determinano. Nella prima versione valeva 1.000.000: azzerava i due angoli e spostava l'inclinazione reale nella traslazione. A stabilizzare la stima devono essere le pose della scacchiera, a distanze e altezze diverse.

---

## 4. Come viene Risolto: Ceres Solver

Per trovare la $R$ e la $t$ che minimizzano l'errore totale, il codice usa **Ceres Solver** (una libreria sviluppata da Google per problemi di ottimizzazione non lineare di grandi dimensioni).

* **Inizializzazione**: Prima di ottimizzare, il codice effettua un calcolo grezzo iniziale usando **solvePnP** (un algoritmo geometrico standard) e una ricerca del **consenso** tra i frame, che prova tutte le ipotesi (sono poche), per scartare i frame errati (outlier) e trovare una stima di partenza decente.
* **Discesa del Gradiente (Levenberg-Marquardt)**: Ceres parte dalla stima iniziale e "cammina" nella direzione in cui l'errore diminuisce più rapidamente (pensa a una pallina che rotola lungo una valle fino al punto più basso).
* **Huber Loss (Funzione di Perdita Robusta)**: Invece di usare i minimi quadrati classici (che amplificano gli errori grandi), per l'errore di riproiezione si usa la *Huber Loss*. Se un angolo viene rilevato molto male (ad esempio per via di un riflesso o di un'ombra), la Huber Loss limita l'impatto di questo errore "attenuandolo", impedendo che un singolo dato errato rovini l'intera calibrazione.

---

## 5. Domande e Risposte Tipiche (Prep per l'esame)

Ecco le domande più probabili che la commissione o il correlatore potrebbero farti, con le risposte pronte in linguaggio chiaro ed efficace:

### D1: Perché avete bisogno di ottimizzare la posa della scacchiera per ogni frame (i parametri locali $dx, dy, dz, da$)? Non basta la posa rilevata dal LiDAR?
> **Risposta:** "La nuvola di punti del LiDAR ha una risoluzione spaziale limitata (specialmente a distanze superiori a qualche metro) e risente del rumore di misura. Rilevare la scacchiera direttamente dai punti LiDAR introduce un piccolo errore di posizione. Introducendo questi piccoli parametri di correzione locali, permettiamo all'ottimizzatore di 'rifinire' la posizione della scacchiera per farla combaciare perfettamente con l'immagine ad alta risoluzione della telecamera, compensando le incertezze del LiDAR senza però allontanarsi troppo dalla misura fisica reale grazie alla regolarizzazione."

### D2: Cos'è l'errore di riproiezione e perché è la metrica principale per valutare la calibrazione?
> **Risposta:** "L'errore di riproiezione misura la distanza in pixel tra il punto in cui ci aspettiamo di vedere un corner 3D proiettato sull'immagine (calcolato tramite le nostre matrici di calibrazione) e il punto in cui la telecamera lo ha effettivamente rilevato. È la metrica standard perché quantifica direttamente l'accuratezza geometrica della nostra calibrazione nel dominio dell'immagine. Va calcolato con un'unica trasformazione per tutti i frame e, meglio ancora, su frame non usati nella stima (leave-one-out): il residuo dopo gli offset per-frame, circa 1,4 px, non misura la qualità degli estrinseci."

### D3: Cos'è il Vincolo dell'Orizzonte (Horizon Constraint) e perché lo avete inserito?
> **Risposta:** "È un vincolo geometrico basato sul montaggio fisico dei sensori sulla vettura. Entrambi sono montati quasi in verticale, quindi l'asse verticale del LiDAR (Z) è vicino all'asse verticale invertito della camera (-Y). Il peso è basso: il vincolo aiuta l'ottimizzatore solo quando le pose della scacchiera non bastano a determinare rollio e beccheggio, senza imporli. Con un peso molto alto, come nella prima versione, i due angoli venivano forzati a zero e l'errore finiva nella traslazione."

### D4: Perché usate la Huber Loss invece di una normale somma dei quadrati degli errori?
> **Risposta:** "La classica somma dei quadrati (L2) è estremamente sensibile ai valori anomali (outliers). Se in un frame un angolo viene rilevato male a causa di un'ombra o di distorsione, l'errore al quadrato diventa enorme e devia l'intera ottimizzazione. La Huber Loss si comporta come un errore quadratico per piccoli scostamenti (dove vogliamo precisione), ma diventa lineare per errori grandi. Questo limita l'influenza delle misure errate, rendendo l'ottimizzazione robusta e stabile."

### D5: Come avete inizializzato i parametri prima di darli in pasto a Ceres?
> **Risposta:** "L'ottimizzazione non lineare ha bisogno di una buona stima iniziale per evitare di cadere in minimi locali errati. Nel nostro codice, eseguiamo prima un algoritmo PnP (Perspective-n-Point) provando le diverse orientazioni simmetriche della scacchiera per ogni frame. Poi confrontiamo tra loro tutte le pose calcolate (come un RANSAC, ma senza estrazione casuale perché le ipotesi sono poche) e teniamo quella su cui concorda il maggior numero di frame: è la stima iniziale di rotazione e traslazione. Solo a quel punto avviamo la minimizzazione globale con Ceres."

### D6: Qual è il vantaggio pratico di usare Ceres Solver rispetto ad altri metodi?
> **Risposta:** "Ceres Solver è una libreria industriale molto efficiente che implementa algoritmi come Levenberg-Marquardt con supporto per la derivazione automatica (AutoDiff). Questo ci permette di calcolare i gradienti esatti della nostra complessa funzione di costo (che include proiezioni prospettiche e distorsioni lenti) senza dover calcolare a mano le derivate parziali (Jacobiani), garantendo una convergenza rapida e numericamente stabile in pochi millisecondi."
