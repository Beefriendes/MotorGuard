#include "tinyml_tree.h"
int tinyml_predict(const double x[19]) {
    if ((double)(float)x[0] <= 0.044286889955401421) {
        return 0;
    } else {
        return 1;
    }
}
