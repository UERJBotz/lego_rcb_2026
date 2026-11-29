MAKEFLAGS += --jobs=2

PYTHON   = .venv/bin/python
PYBRICKS = .venv/bin/pybricksdev
AMPY     = .venv/bin/ampy

NOME_CABECA = "spike1"
NOME_BRACO  = "spike0"
PORTA_RABO ?= /dev/ttyUSB0

UPLOAD = $(PYTHON) tools/upload.py
RUN    = $(PYTHON) tools/run.py

.PHONY: all cabeca braco
all: cabeca braco

#! colocar os outros módulos como dependência
cabeca: cabeca.py
	$(UPLOAD) $(NOME_CABECA) $<
braco:  braco.py
	$(UPLOAD) $(NOME_BRACO) $<


.PHONY: imediato cabeca_imediato braco_imediato
imediato: cabeca_imediato braco_imediato

cabeca_imediato:
	$(RUN) $(NOME_CABECA)
braco_imediato:
	$(RUN) $(NOME_BRACO)


.PHONY: teste cabeca_teste braco_teste
teste: cabeca_teste braco_teste

TESTE_BRACO  = "__teste_braco__.py"
TESTE_CABECA = "__teste_cabeca__.py"

cabeca_teste: $(TESTE_CABECA)
	$(UPLOAD) $(NOME_CABECA) $<
braco_teste:  $(TESTE_BRACO)
	$(UPLOAD) $(NOME_BRACO) $<

$(TESTE_CABECA): cabeca.py
	echo -n "TESTE = DEBUG = True;" > $@; cat $< >> $@
$(TESTE_BRACO): braco.py
	echo -n "TESTE = DEBUG = True;" > $@; cat $< >> $@


.PHONY: rabo
#! ver algum jeito de não fazer upload sem precisar
# #! if grep -q $< <<<"$(AMPY) ls"; then echo "já tá" fi
# #! if ! "$(AMPY) get $<"; then echo "não tá" fi
rabo:: rabo_principais
rabo:: cores.py
	$(AMPY) --port $(PORTA_RABO) put $<
rabo:: lib/polyfill.py
	$(AMPY) --port $(PORTA_RABO) put $< $<
rabo:: lib/servo_vendra.py
	$(AMPY) --port $(PORTA_RABO) put $< $<
rabo_buscar_id:
	$(AMPY) --port $(PORTA_RABO) put lib/servo_vendra.py lib/servo_vendra.py
	$(AMPY) --port $(PORTA_RABO) run tools/buscar_id_servo_vendra.py
rabo:: firmware/tcs3472.py
	$(AMPY) --port $(PORTA_RABO) put $<
rabo:: firmware/vl53l0x.py
	$(AMPY) --port $(PORTA_RABO) put $<
rabo:: firmware/boot.py
	$(AMPY) --port $(PORTA_RABO) put $<
rabo:: firmware/bleradio.py
	$(AMPY) --port $(PORTA_RABO) put $<
rabo:: rabo_monitor

.PHONY: rabo_principais rabo_monitor
.PHONY: rabo_main rabo_blt rabo_comum rabo_monitor
rabo_principais:: rabo_main
rabo_principais:: rabo_blt
rabo_principais:: rabo_comum
rabo_main: rabo.py
	$(AMPY) --port $(PORTA_RABO) put $< main.py
rabo_blt: bluetooth.py
	$(AMPY) --port $(PORTA_RABO) put $< blt.py
rabo_comum: comum.py
	$(AMPY) --port $(PORTA_RABO) put $<
rabo_monitor:
	minicom -D $(PORTA_RABO)

.PHONY: clean
clean:
	rm -f $(TESTE_CABECA)
	rm -f $(TESTE_BRACO)

