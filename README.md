# robot-path-planning 🤖🗺️

Mobil robotlar için iki klasik yol planlama algoritmasının Python
implementasyonu: **A\*** (ızgara tabanlı, kesin en kısa yol) ve **RRT**
(sürekli uzayda hızlı rastgele ağaç arama).

## 🧭 Algoritmalar

### A* (A-star)
Izgara (grid) haritada engellerden kaçınarak başlangıçtan hedefe **en kısa**
yolu garanti eden, öklid mesafe sezgiselini (heuristic) kullanan bir arama
algoritmasıdır.

```mermaid
flowchart TD
    A[Başla: start düğümü] --> B{Open set boş mu?}
    B -- Evet --> F[Yol bulunamadı]
    B -- Hayır --> C[En düşük f-score'lu düğümü al]
    C --> D{Hedefe ulaşıldı mı?}
    D -- Evet --> E[Yolu geri izle ve döndür]
    D -- Hayır --> G[Komşuları değerlendir, g/f-score güncelle]
    G --> B
```

### RRT (Rapidly-exploring Random Tree)
Sürekli 2D uzayda rastgele noktalar örnekleyerek başlangıçtan itibaren bir
arama ağacı büyütür; yüksek boyutlu ya da karmaşık engelli ortamlarda A*'a
göre daha ölçeklenebilirdir.

```mermaid
flowchart TD
    A[Ağacı start ile başlat] --> B[Rastgele nokta örnekle]
    B --> C[Ağaçtaki en yakın düğümü bul]
    C --> D[step_size kadar o yöne ilerle]
    D --> E{Engelle çarpışıyor mu?}
    E -- Evet --> B
    E -- Hayır --> F[Yeni düğümü ağaca ekle]
    F --> G{Hedefe yeterince yakın mı?}
    G -- Evet --> H[Yolu geri izle ve döndür]
    G -- Hayır --> B
```

## 🚀 Kullanım

```bash
git clone https://github.com/OzgeCndn/robot-path-planning.git
cd robot-path-planning
python demo.py
```

Örnek çıktı:

```
=== A* Demo (10x10 grid) ===
Başlangıç: (0, 0) -> Hedef: (9, 9)
Yol uzunluğu: 11 adım

=== RRT Demo (50x50 sürekli uzay) ===
Başlangıç: (0.0, 0.0) -> Hedef: (45.0, 45.0)
Ağaçtaki yol uzunluğu: 41 nokta
```

## ✅ Testler

```bash
pip install pytest
pytest -v
```

5/5 test geçiyor: yol bulma, engelli hedefte `None` dönme ve engellerden
kaçınma davranışları doğrulanmıştır.

## 📁 Proje yapısı

```
robot-path-planning/
├── astar.py           # Izgara tabanlı A* implementasyonu
├── rrt.py              # Sürekli uzayda RRT implementasyonu
├── demo.py             # Her iki algoritma için örnek senaryo
├── test_planning.py    # pytest test paketi
└── README.md
```

## 📄 Lisans

MIT — detaylar için [LICENSE](LICENSE) dosyasına bakın.
