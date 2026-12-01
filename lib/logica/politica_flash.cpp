#include "politica_flash.h"

namespace logica {

bool pode_gravar_flash(bool estado_desligado, bool rele_fechado) {
    return estado_desligado && !rele_fechado;
}

}  // namespace logica
