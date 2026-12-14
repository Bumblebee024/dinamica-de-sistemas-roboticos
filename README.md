# Projeto HOPE — Manipulador R-P-R de 3 GDL (Robotics Toolbox, MATLAB)

SEM0590 – Dinâmica de Sistemas Robóticos (EESC/USP). Manipulador planar
**rotacional – prismático – rotacional** que posiciona e orienta o esguicho de uma
mangueira de incêndio sobre uma plataforma robótica móvel.

## Estrutura

```
HOPE_Simulacao/
├── main_HOPE.m              # programa principal (menu no terminal)
├── executar_trajetoria.m    # roda direto a trajetória cartesiana da missão
├── extras_urdf_RST.m        # (opcional) URDF na Robotics System Toolbox
├── TUTORIAL_MATLAB.md       # passo a passo de teste
├── src/
│   ├── hope_parametros.m        geometria, limites, massas, CGs e inércias
│   ├── hope_dh.m                matriz DH clássica (implementação própria)
│   ├── hope_cd.m                cinemática direta (própria)
│   ├── hope_ci.m                cinemática inversa analítica (própria)
│   ├── hope_jacobiano.m         jacobiano planar, geométrico e sua derivada
│   ├── hope_dinamica_EL.m       dinâmica inversa por Euler–Lagrange
│   ├── hope_criar_robo.m        SerialLink com DH, massas, CGs e inércias
│   ├── hope_qRTB.m              conversão q (modelo) -> q (toolbox): d2 = L + q2
│   ├── hope_quintico.m          perfil 3-4-5
│   ├── hope_traj_juntas.m       movimento ponto a ponto (CD/CI)
│   ├── hope_traj_cartesiana.m   trajetória no ESPAÇO CARTESIANO
│   ├── hope_missao.m            pontos de passagem da missão de combate
│   ├── hope_esforcos.m          torques/forças: Euler–Lagrange e rne
│   ├── hope_graficos.m          posição, velocidade, aceleração e esforço
│   ├── hope_cena.m / hope_animar.m   animação (robo.plot/animate + malhas STL)
│   ├── hope_mesh_transformacoes.m    pose de cada peça do CAD
│   ├── hope_ler_stl.m           leitor de STL binário
│   ├── hope_ler_numero.m        leitura de números no terminal
│   └── hope_validacao.m         conferência com fkine, jacob0 e rne
├── meshes/   peças do CAD em STL (mm)
├── urdf/hope.urdf   descrição URDF com malhas, massas e inércias
└── resultados/      figuras geradas pela simulação
```

## Requisitos
* MATLAB R2016b ou superior.
* Robotics Toolbox for MATLAB de Peter Corke, versão 10.x (RVC 2ª ed.).

## Execução rápida
1. Rode `startup_rvc` da toolbox (ou instale o .mltbx).
2. Abra a pasta `HOPE_Simulacao` no MATLAB e execute `main_HOPE`.
3. Siga o menu: `1` CD, `2` CI, `3` missão cartesiana, `4` reta até uma pose, `5` validação.

Veja o passo a passo completo em [TUTORIAL_MATLAB.md](TUTORIAL_MATLAB.md).

## Correção importante (modelagem na toolbox)
A junta prismática **não** usa `'offset'`. O `rne` em código M da toolbox
(`SerialLink/rne_dh.m`) usa `d = q(j)` para juntas prismáticas e ignora o offset,
enquanto `fkine` usa `d = q + offset`. Com `offset = L` a cinemática ficava certa, mas
a dinâmica errava em até ~4 N·m. Agora a toolbox recebe `d2 = L + q2` via
`hope_qRTB`, e Euler–Lagrange e `rne` coincidem com erro da ordem de 1e-14.
