# Tutorial — como testar a simulação HOPE no MATLAB

Tempo estimado: 15 minutos.

## 1. Instalar a Robotics Toolbox (Peter Corke)
1. Baixe a **Robotics Toolbox for MATLAB 10.x** (arquivo `RVC2-copy.mltbx` ou
   `Robotics Toolbox for MATLAB.mltbx`) em https://petercorke.com/toolboxes/robotics-toolbox/
   ou no GitHub `petercorke/robotics-toolbox-matlab`.
2. Dê duplo clique no `.mltbx` com o MATLAB aberto (instala sozinho) **ou**, se
   baixou a pasta `rvctools`, rode no Command Window:
   ```matlab
   run('C:\caminho\para\rvctools\startup_rvc.m')
   ```
3. Teste a instalação:
   ```matlab
   which SerialLink      % deve mostrar o caminho da toolbox
   ```

> Atenção: **não** confunda com a *Robotics System Toolbox* da MathWorks. O
> trabalho usa a toolbox de Peter Corke (`SerialLink`, `Link`, `fkine`, `rne`…).

## 2. Abrir o projeto
1. Descompacte `HOPE_Simulacao.zip`.
2. No MATLAB, em *Current Folder*, entre na pasta `HOPE_Simulacao`.
3. Digite `main_HOPE` e pressione Enter. Aparece:
   * a janela 3D com o modelo da toolbox (traços azuis) e as **malhas do CAD**
     (plataforma, torre, braço, haste telescópica e suporte do esguicho);
   * no Command Window, a tabela DH impressa por `disp(robo)` e o menu.

Se aparecer o erro *“Robotics Toolbox nao encontrada”*, volte ao passo 1.

## 3. Primeiro teste: validação automática (opção 5)
Digite `5`. Saída esperada (valores aproximados):
```
CD propria  x  fkine          : erro max = ~1e-16
CI propria  -> CD (ida/volta) : erro max = ~1e-15
Jacobiano   x  jacob0         : erro max = ~1e-16
Jacobiano   x  dif. finitas   : erro max = ~1e-10
Euler-Lagrange x rne          : erro max = ~1e-14 N ou N.m
Caso q=[30 graus, 0.15 m, -15 graus] (relatorio):
  tau EL             = [  3.67433 -16.37175   0.08493]
  tau rne (d=L+q2)   = [  3.67433 -16.37175   0.08493]
  tau rne com offset = [  1.87600 -16.36800   0.08234]  <- forma antiga
RESULTADO: TODOS OS TESTES PASSARAM.
```
A última linha mostra o erro antigo (com `'offset'` na prismática), só para comparação.

## 4. Cinemática direta (opção 1)
Digite `1` e informe, por exemplo:
```
q1 [graus]: 30
q2 [m] (0 a 0.32): 0.15
q3 [graus]: -15
```
O robô se move até a posição e o terminal imprime:
```
x   = +0.19088 m
y   = +0.03762 m
z   = +0.00000 m
phi = -75.000 graus
```
e a matriz homogênea `B_T_P`.

## 5. Cinemática inversa (opção 2)
Digite `2` e informe, por exemplo:
```
x [m]: 0.55
y [m]: 0.42
phi [graus] ...: 0
```
Resultado esperado: `q1 = 90 graus`, `q2 = 0.27 m`, `q3 = 0 graus`, mais a conferência
pela CD. Teste também uma pose impossível (ex.: `x = 1`, `y = 0.4`, `phi = 0`):
aparece *POSE INALCANCAVEL* com o motivo.

## 6. Trajetória cartesiana da missão (opção 3)
Digite `3`. O esguicho percorre retas no plano entre 6 pontos de passagem
(transporte → avanço → ataque horizontal → jato a +25° → base das chamas a −20° → retorno),
em 13 s. Ao final:
* figura **Juntas**: 12 gráficos (posição, velocidade, aceleração e esforço de cada junta;
  no esforço, Euler–Lagrange em linha cheia e `rne` da toolbox tracejado, sobrepostos);
* figura **Cartesiano**: caminho do esguicho, pose no tempo e erro de posição;
* as figuras são salvas em `resultados/`;
* no terminal: erro máximo de posição (~1e-16 m), diferença EL × rne (~1e-14)
  e picos: |τ1| ≈ 9,75 N·m, |f2| ≈ 19,13 N, |τ3| ≈ 0,30 N·m.

Para gerar só a trajetória (ex.: para gravar o vídeo), rode `executar_trajetoria`.

## 7. Reta até uma pose digitada (opção 4)
Parte da pose atual e vai em linha reta (espaço cartesiano) até a pose informada,
com a duração escolhida. Exemplo a partir da posição da missão: `x = 0.45`, `y = 0.55`,
`phi = 10`, `duracao = 3`. Se algum ponto do caminho sair do alcance, o programa avisa e não move.

## 8. Ajustes úteis
Em `src/hope_parametros.m`:
* `p.usarMesh = false` — desliga as malhas STL (animação mais leve);
* `p.passoAnim` — aumente para animar mais rápido;
* `p.tMov` — duração dos movimentos de CD/CI.

## 9. Problemas comuns
| Sintoma | Solução |
|---|---|
| `Undefined function 'SerialLink'` | Rode `startup_rvc` (passo 1). |
| Animação muito lenta | `p.usarMesh = false` ou `p.passoAnim = 5`. |
| Figura sem malha / erro em `meshes` | Execute a partir da pasta `HOPE_Simulacao` sem renomear subpastas. |
| `tau rne com offset` igual ao correto | Normal se a toolbox tiver o MEX `frne` compilado (ele trata o offset); o código final não depende disso. |
