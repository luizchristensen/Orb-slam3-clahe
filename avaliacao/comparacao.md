# Comparação ORB-SLAM3 RGB-D: CLAHE desligado × ligado

Pares de entrada por condição: 1062.
Pares de entrada com referência: 1062/1062.
Timestamps comuns às duas condições e à referência: 1062.

| Métrica | Sem CLAHE | Com CLAHE |
| --- | ---: | ---: |
| Poses exportadas / pares (cobertura) | 1062/1062 (100,00%) | 1062/1062 (100,00%) |
| Quadros-chave exportados | 48 | 49 |
| RMSE do ATE de posição (cm) | 2,480 | 1,837 |
| ATE médio (cm) | 2,195 | 1,654 |
| P95 do ATE (cm) | 4,163 | 3,216 |

ATE: erro 3D após alinhamento rígido independente por condição, sem ajuste de escala, nos mesmos timestamps.
Cobertura é a fração de pares com pose exportada; não mede precisão nem conta diretamente perdas e recuperações.
