/*
  ============================================================
  PROJET MICRO-FUSÉE - CÔTÉ RÉCEPTEUR (station au sol)
  ============================================================
  Module RF  : HC-12 (en mode récepteur), 9600 bauds
  Rôle       : Recevoir la trame binaire envoyée par l'émetteur,
               vérifier son intégrité (synchro + CRC), et
               afficher/exploiter les données déjà filtrées.

  IMPORTANT : la structure TrameCapteurs ci-dessous DOIT être
  identique octet pour octet à celle du fichier emetteur.ino.
  Si vous modifiez un côté, modifiez l'autre en même temps.

  *** CORRECTION CRITIQUE ***
  La version précédente utilisait SoftwareSerial(2,3). Ce port
  série "logiciel" désactive les interruptions pendant chaque
  octet reçu et n'a quasiment pas de buffer : dès que la boucle
  passait du temps dans les ~13 Serial.print() d'affichage d'une
  trame, des octets du HC-12 arrivaient pendant ce temps et
  étaient perdus. La machine à états se resynchronisait alors
  n'importe où dans le flux (parfois en plein milieu d'un float),
  d'où des trames décalées avec des valeurs aberrantes sur TOUS
  les capteurs en même temps.
  -> Remplacé par Serial1 (UART matériel), qui reçoit en arrière-
     plan via interruption + buffer, sans perte pendant l'affichage.
  Cela nécessite une carte récepteur disposant d'un UART matériel
  libre en plus du port USB (ex: Nano 33 BLE Sense Rev2, comme
  l'émetteur). Un Uno/Nano classique n'a qu'un seul UART (partagé
  avec l'USB) et ne convient donc plus ici.

  -----------------------------------------------------------
  CÂBLAGE HC-12 (récepteur) -> Arduino Nano 33 BLE Sense Rev2
  -----------------------------------------------------------
  HC-12 VCC  -> 3.3V   (carte non tolérante 5V : ne jamais
                         alimenter/câbler le HC-12 en 5V ici)
  HC-12 GND  -> GND
  HC-12 RXD  -> Pin D1 (TX1, UART matériel Serial1)
  HC-12 TXD  -> Pin D0 (RX1, UART matériel Serial1)
*/

#define HC12 Serial1

// ---------- Structure de la trame (IDENTIQUE à l'émetteur) ----------
#pragma pack(push, 1)
struct TrameCapteurs {
  uint8_t  sync1;
  uint8_t  sync2;
  uint32_t timestamp_ms;
  float    accel_x;
  float    accel_y;
  float    accel_z;
  float    g_total;
  float    gyro_x;
  float    gyro_y;
  float    gyro_z;
  float    pression_hpa;
  float    altitude_m;
  float    temperature_c;
  float    humidite_pct;
  uint8_t  checksum;
};
#pragma pack(pop)

const size_t TAILLE_TRAME = sizeof(TrameCapteurs);

uint8_t buffer[sizeof(TrameCapteurs)];
size_t  indexBuffer = 0;

enum EtatReception {
  ATTENTE_SYNC1,
  ATTENTE_SYNC2,
  RECEPTION_DONNEES
};
EtatReception etat = ATTENTE_SYNC1;

unsigned long trameValides = 0;
unsigned long trameInvalides = 0;

// ============================================================
// CRC-8 (poly 0x07, init 0x00) — remplace le XOR 8 bits trop
// faible : un simple XOR ne détecte pas deux erreurs qui se
// compensent, alors qu'un CRC-8 a un bien meilleur pouvoir de
// détection sur une liaison radio bruitée. DOIT être identique
// à la fonction calculerCRC8() côté émetteur.
// ============================================================
uint8_t calculerCRC8(uint8_t* donnees, size_t longueur) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < longueur; i++) {
    crc ^= donnees[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

void setup() {
  Serial.begin(115200);
  HC12.begin(9600);

  Serial.println(F("=== Station de réception - en attente de données ==="));
  Serial.println(F("timestamp_ms;accel_x;accel_y;accel_z;g_total;gyro_x;gyro_y;gyro_z;pression_hpa;altitude_m;temperature_c;humidite_pct"));
}

void loop() {
  while (HC12.available() > 0) {
    uint8_t octet = HC12.read();
    traiterOctetRecu(octet);
  }
}

void traiterOctetRecu(uint8_t octet) {
  switch (etat) {

    case ATTENTE_SYNC1:
      if (octet == 0xAA) {
        buffer[0] = octet;
        indexBuffer = 1;
        etat = ATTENTE_SYNC2;
      }
      break;

    case ATTENTE_SYNC2:
      if (octet == 0x55) {
        buffer[1] = octet;
        indexBuffer = 2;
        etat = RECEPTION_DONNEES;
      } else if (octet == 0xAA) {
        indexBuffer = 1;
      } else {
        etat = ATTENTE_SYNC1;
      }
      break;

    case RECEPTION_DONNEES:
      buffer[indexBuffer] = octet;
      indexBuffer++;

      if (indexBuffer >= TAILLE_TRAME) {
        validerEtAfficherTrame();
        etat = ATTENTE_SYNC1;
        indexBuffer = 0;
      }
      break;
  }
}

void validerEtAfficherTrame() {
  TrameCapteurs trame;
  memcpy(&trame, buffer, TAILLE_TRAME);

  uint8_t crcCalcule = calculerCRC8(buffer, TAILLE_TRAME - 1);

  if (crcCalcule == trame.checksum) {
    trameValides++;
    afficherTrame(trame);
  } else {
    trameInvalides++;
    Serial.print(F("[TRAME REJETÉE - CRC invalide] Total rejets: "));
    Serial.println(trameInvalides);
  }

  if ((trameValides + trameInvalides) % 50 == 0 && (trameValides + trameInvalides) > 0) {
    float tauxErreur = 100.0 * trameInvalides / (trameValides + trameInvalides);
    Serial.print(F(">> Qualité liaison : "));
    Serial.print(trameValides);
    Serial.print(F(" valides / "));
    Serial.print(trameInvalides);
    Serial.print(F(" rejetées ("));
    Serial.print(tauxErreur);
    Serial.println(F("% erreur)"));
  }
}

void afficherTrame(const TrameCapteurs &t) {
  Serial.print(t.timestamp_ms);    Serial.print(';');
  Serial.print(t.accel_x, 4);      Serial.print(';');
  Serial.print(t.accel_y, 4);      Serial.print(';');
  Serial.print(t.accel_z, 4);      Serial.print(';');
  Serial.print(t.g_total, 4);      Serial.print(';');
  Serial.print(t.gyro_x, 4);       Serial.print(';');
  Serial.print(t.gyro_y, 4);       Serial.print(';');
  Serial.print(t.gyro_z, 4);       Serial.print(';');
  Serial.print(t.pression_hpa, 4); Serial.print(';');
  Serial.print(t.altitude_m, 4);   Serial.print(';');
  Serial.print(t.temperature_c, 4);Serial.print(';');
  Serial.println(t.humidite_pct, 4);
}
