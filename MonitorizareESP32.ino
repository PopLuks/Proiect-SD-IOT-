#include <Arduino.h>
#include <DHT.h>
#include <LittleFS.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>
#include <time.h>

constexpr char WIFI_SSID[] = "TP-Link_0E32";
constexpr char WIFI_PASSWORD[] = "72000847";
constexpr char MQTT_HOST[] = "ye0b151e.ala.dedicated.aws.emqxcloud.com";
constexpr uint16_t MQTT_PORT = 8883;
constexpr char MQTT_USER[] = "root";
constexpr char MQTT_PASSWORD[] = "dev";
constexpr char MQTT_CA_PEM[] = R"PEM(
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
)PEM";
constexpr char TOPIC_MASURATORI[] = "statie/dht11/masuratori";
constexpr char TOPIC_ABATERI[] = "statie/dht11/abateri";

constexpr uint8_t PIN_DHT = 4;  // D04 / GPIO4
constexpr float PRAG_TEMP_C = 30.0f;
constexpr float PRAG_UMIDITATE = 70.0f;
constexpr uint32_t INTERVAL_CITIRE_MS = 2500;
constexpr uint32_t DURATA_DEPASIRE_MS = 30000;
constexpr uint32_t INTERVAL_RECONECTARE_MS = 5000;
constexpr time_t TIMP_MINIM_VALID = 1704067200;  // 1 ianuarie 2024 UTC
constexpr char CALE_JURNAL[] = "/abateri.jsonl";

struct Limita {
  Limita(const char* nume, float valoarePrag) : masuratoare(nume), prag(valoarePrag) {}

  const char* masuratoare;
  float prag;
  bool depasita = false;
  bool alertaEmisa = false;
  uint32_t inceputMs = 0;
};

struct MesajMqtt {
  const char* topic;
  char continut[256];
};

DHT dht(PIN_DHT, DHT11);
WiFiClientSecure clientTls;
PubSubClient mqtt(clientTls);
QueueHandle_t coadaMqtt = nullptr;
Limita limitaTemperatura{"temperatura_c", PRAG_TEMP_C};
Limita limitaUmiditate{"umiditate_pct", PRAG_UMIDITATE};
char idClient[24];
unsigned long idSesiune = 0;
uint32_t ultimaCitireMs = 0;
bool jurnalDisponibil = false;
bool eroareSenzor = false;

void publica(const char* topic, const char* mesaj) {
  if (coadaMqtt == nullptr) {
    return;
  }

  MesajMqtt intrare{};
  intrare.topic = topic;
  snprintf(intrare.continut, sizeof(intrare.continut), "%s", mesaj);
  if (xQueueSend(coadaMqtt, &intrare, 0) != pdTRUE) {
    Serial.printf("Coada MQTT plina pentru %s.\n", topic);
  }
}

void inregistreaza(const Limita& limita, const char* eveniment, uint32_t acumMs,
                   const char* valoareJson) {
  char mesaj[256];
  snprintf(mesaj, sizeof(mesaj),
           "{\"sesiune\":\"%08lx\",\"masuratoare\":\"%s\",\"eveniment\":\"%s\","
           "\"t_ms\":%lu,\"inceput_ms\":%lu,\"durata_ms\":%lu,"
           "\"valoare\":%s,\"prag\":%.1f}",
           idSesiune, limita.masuratoare, eveniment,
           static_cast<unsigned long>(acumMs),
           static_cast<unsigned long>(limita.inceputMs),
           static_cast<unsigned long>(acumMs - limita.inceputMs),
           valoareJson, limita.prag);

  Serial.println(mesaj);

  if (jurnalDisponibil) {
    File jurnal = LittleFS.open(CALE_JURNAL, FILE_APPEND);
    if (!jurnal || jurnal.printf("%s\n", mesaj) != strlen(mesaj) + 1) {
      Serial.println("Eroare la scrierea jurnalului.");
    }
  }

  publica(TOPIC_ABATERI, mesaj);
}

void intrerupeAbaterea(Limita& limita, uint32_t acumMs) {
  if (limita.depasita) {
    inregistreaza(limita, "intrerupt", acumMs, "null");
    limita.depasita = false;
  }
}

void verificaLimita(Limita& limita, float valoare, uint32_t acumMs) {
  char valoareJson[16];
  snprintf(valoareJson, sizeof(valoareJson), "%.1f", valoare);

  if (valoare <= limita.prag) {
    if (limita.depasita) {
      inregistreaza(limita, "sfarsit", acumMs, valoareJson);
      limita.depasita = false;
    }
    return;
  }

  if (!limita.depasita) {
    limita.inceputMs = acumMs;
    limita.depasita = true;
    limita.alertaEmisa = false;
    inregistreaza(limita, "inceput", acumMs, valoareJson);
  }

  if (!limita.alertaEmisa && acumMs - limita.inceputMs >= DURATA_DEPASIRE_MS) {
    limita.alertaEmisa = true;
    inregistreaza(limita, "alerta", acumMs, valoareJson);
  }
}

void citesteSenzorul() {
  const float temperatura = dht.readTemperature();
  const float umiditate = dht.readHumidity();
  const uint32_t acumMs = millis();

  if (!isfinite(temperatura) || !isfinite(umiditate)) {
    intrerupeAbaterea(limitaTemperatura, acumMs);
    intrerupeAbaterea(limitaUmiditate, acumMs);
    if (!eroareSenzor) {
      Serial.println("Citire DHT11 invalida. Verifica alimentarea si pinul DATA.");
    }
    eroareSenzor = true;
    return;
  }

  if (eroareSenzor) {
    Serial.println("Citirea DHT11 a revenit.");
    eroareSenzor = false;
  }

  char mesaj[160];
  snprintf(mesaj, sizeof(mesaj),
           "{\"sesiune\":\"%08lx\",\"t_ms\":%lu,\"temperatura_c\":%.1f,\"umiditate_pct\":%.1f}",
           idSesiune, static_cast<unsigned long>(acumMs), temperatura, umiditate);
  Serial.println(mesaj);
  verificaLimita(limitaTemperatura, temperatura, acumMs);
  verificaLimita(limitaUmiditate, umiditate, acumMs);
  publica(TOPIC_MASURATORI, mesaj);
}

// Conectarea prin TLS ruleaza separat ca sa nu intarzie citirile DHT11.
void ruleazaMqtt(void*) {
  bool ntpPornit = false;
  uint32_t ultimaIncercareMs = millis() - INTERVAL_RECONECTARE_MS;

  for (;;) {
    const uint32_t acumMs = millis();
    const bool wifiConectat = WiFi.status() == WL_CONNECTED;

    if (wifiConectat) {
      if (!ntpPornit) {
        configTime(0, 0, "pool.ntp.org", "time.cloudflare.com");
        ntpPornit = true;
      }

      if (mqtt.connected()) {
        mqtt.loop();
      } else if (acumMs - ultimaIncercareMs >= INTERVAL_RECONECTARE_MS) {
        if (time(nullptr) < TIMP_MINIM_VALID) {
          Serial.println("Astept sincronizarea NTP pentru verificarea certificatului.");
        } else if (mqtt.connect(idClient, MQTT_USER, MQTT_PASSWORD)) {
          Serial.printf("MQTT TLS conectat la %s:%u.\n", MQTT_HOST, static_cast<unsigned>(MQTT_PORT));
        } else {
          Serial.printf("Conectare MQTT esuata (cod %d).\n", mqtt.state());
          char detaliiTls[128];
          if (clientTls.lastError(detaliiTls, sizeof(detaliiTls)) != 0) {
            Serial.println(detaliiTls);
          }
        }
        ultimaIncercareMs = millis();
      }
    }

    MesajMqtt mesaj;
    if (xQueueReceive(coadaMqtt, &mesaj, pdMS_TO_TICKS(20)) == pdTRUE &&
        wifiConectat && mqtt.connected() && !mqtt.publish(mesaj.topic, mesaj.continut)) {
      Serial.printf("Publicare MQTT esuata pe %s.\n", mesaj.topic);
    }
  }
}

void comenziJurnal() {
  const int comanda = Serial.read();
  if (comanda == 'F' && !jurnalDisponibil) {
    jurnalDisponibil = LittleFS.begin(true);
    Serial.println(jurnalDisponibil ? "Jurnal pregatit." : "Initializare LittleFS esuata.");
  }

  if (comanda == 'J' && jurnalDisponibil) {
    File jurnal = LittleFS.open(CALE_JURNAL, FILE_READ);
    if (!jurnal) {
      Serial.println("Jurnalul este gol sau fisierul nu poate fi deschis.");
      return;
    }
    while (jurnal.available()) {
      char bloc[128];
      const size_t citite = jurnal.readBytes(bloc, sizeof(bloc));
      if (citite == 0) {
        break;
      }
      Serial.write(reinterpret_cast<const uint8_t*>(bloc), citite);
    }
  }
}

void setup() {
  Serial.begin(115200);
  idSesiune = static_cast<unsigned long>(esp_random());
  snprintf(idClient, sizeof(idClient), "dht11-%012llx",
           static_cast<unsigned long long>(ESP.getEfuseMac()));

  jurnalDisponibil = LittleFS.begin();
  if (!jurnalDisponibil) {
    Serial.println("LittleFS indisponibil. Trimite F pentru initializarea partitiei jurnalului.");
  }

  dht.begin();
  ultimaCitireMs = millis();
  if (strcmp(MQTT_HOST, "ADRESA_DEPLOYMENT_EMQX") == 0 ||
      strstr(MQTT_CA_PEM, "-----BEGIN CERTIFICATE-----") == nullptr) {
    Serial.println("Completeaza in sketch adresa EMQX, contul MQTT si certificatul CA.");
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  clientTls.setCACert(MQTT_CA_PEM);
  clientTls.setHandshakeTimeout(5);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setSocketTimeout(3);
  if (!mqtt.setBufferSize(384)) {
    Serial.println("Nu s-a putut mari bufferul MQTT.");
  }

  coadaMqtt = xQueueCreate(12, sizeof(MesajMqtt));
  if (coadaMqtt == nullptr) {
    Serial.println("Nu s-a putut crea coada MQTT.");
    return;
  }
  if (xTaskCreate(ruleazaMqtt, "mqtt-tls", 8192, nullptr, 1, nullptr) != pdPASS) {
    vQueueDelete(coadaMqtt);
    coadaMqtt = nullptr;
    Serial.println("Nu s-a putut porni conexiunea MQTT.");
  }
}

void loop() {
  const uint32_t acumMs = millis();
  if (acumMs - ultimaCitireMs >= INTERVAL_CITIRE_MS) {
    ultimaCitireMs = acumMs;
    citesteSenzorul();
  }

  comenziJurnal();
  delay(1);
}
