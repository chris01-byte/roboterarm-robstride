# Wie ein Auftrag an den Arm ausging, fuer alle drei Aktionen gleich. Vertrag: contracts/auftrag.md

bool gelungen
string grund                        # ein Wort, etwa "gegriffen" oder "zu_schwer". Alle stehen im Vertrag
string text                         # ein bis drei Saetze fuer die Person

# Was der Roboter als Naechstes tun soll
uint8 WEITER=0                      # gelungen, der naechste Schritt
uint8 NOCHMAL=1                     # derselbe Auftrag noch einmal, ohne wegzufahren
uint8 ANDERS_STEHEN=2               # wegfahren und neu heranfahren, an ort, wenn dort eine Stelle steht
uint8 PERSON=3                      # noch ein Versuch hilft nicht. text sagt der Person, warum
uint8 weiter

# Wie darf der Roboter jetzt fahren? Das gilt nach jedem Auftrag, auch nach einem misslungenen
uint8 STEHEN=0                      # gar nicht, der Arm ist im Weg. Zuerst "Haltung"
uint8 ZURUECK=1                     # nur gerade von der Flaeche weg, der Arm haelt so lange still
uint8 UEBERALL=2                    # ueberallhin, der Arm haengt oder ist in der Fahrhaltung
uint8 fahren

bool in_der_hand                    # haelt der Greifer jetzt etwas?
float32 gewicht_kg                  # so schwer ist es, 0: nicht gewogen
geometry_msgs/PointStamped ort      # wo der Gegenstand steht, gemessen, z: Hoehe der Flaeche. Ohne frame_id: nicht gemessen
