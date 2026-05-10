#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>

/* --- Structure de données d'un drone --- */
typedef struct {
    int   id;   /* identifiant unique */
    float x;    /* coordonnée X (mètres) */
    float y;    /* coordonnée Y (mètres) */
    float z;    /* coordonnée Z, altitude */
} Drone;

/* --- Constantes --- */
#define N 10000        /* nombre de drones */
#define ESPACE 1000.0f /* espace aérien en mètres */
#define FENETRE 10     /* taille de la fenêtre de comparaison */

/* ==================================================
   FONCTION : distance euclidienne entre 2 drones
   d = sqrt((x2-x1)² + (y2-y1)² + (z2-z1)²)
   On utilise des pointeurs, PAS de crochets []
   ================================================== */
float distance(Drone *a, Drone *b) {
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

/* ==================================================
   FONCTION : comparateur pour qsort()
   Trie les drones par leur coordonnée X croissante
   ================================================== */
int comparerParX(const void *a, const void *b) {
    float diff = ((Drone*)a)->x - ((Drone*)b)->x;
    if (diff < 0) return -1;
    if (diff > 0) return  1;
    return 0;
}

/* ==================================================
   FONCTION : génère N drones avec des positions
   aléatoires dans l'espace aérien
   Navigation EXCLUSIVEMENT par arithmétique de
   pointeurs — interdit : essaim[i]
   ================================================== */
void genererDrones(Drone *essaim, int n) {
    Drone *p = essaim;          /* pointeur courant */
    Drone *fin = essaim + n;    /* sentinelle de fin */
    int compteur = 0;

    while (p != fin) {
        p->id = compteur;
        p->x  = ((float)rand() / RAND_MAX) * ESPACE;
        p->y  = ((float)rand() / RAND_MAX) * ESPACE;
        p->z  = ((float)rand() / RAND_MAX) * ESPACE;
        p++;       /* avancer d'un Drone en mémoire */
        compteur++;
    }
}

/* ==================================================
   FONCTION PRINCIPALE : trouve la paire de drones
   la plus proche après tri sur l'axe X.
   ================================================== */
void trouverPaireProche(Drone *essaim, int n,
                          int *id1, int *id2,
                          float *distMin) {
    /* Étape 1 : trier par X (O(n log n)) */
    qsort(essaim, n, sizeof(Drone), comparerParX);

    *distMin = 1e30f;   /* distance minimale initiale = infini */
    *id1 = -1;
    *id2 = -1;

    /* Étape 2 : fenêtre glissante (O(n * FENETRE)) */
    Drone *courant = essaim;        /* pointeur sur drone i */
    Drone *fin     = essaim + n;    /* sentinelle */

    while (courant != fin) {
        /* voisin j = courant+1 jusqu'à courant+FENETRE */
        Drone *voisin = courant + 1;
        Drone *borneF = courant + FENETRE + 1;
        if (borneF > fin) borneF = fin; /* ne pas dépasser */

        while (voisin != borneF) {
            float d = distance(courant, voisin);
            if (d < *distMin) {
                *distMin = d;
                *id1 = courant->id;
                *id2 = voisin->id;
            }
            voisin++; /* pointeur suivant */
        }
        courant++; /* drone suivant */
    }
}

/* ==================================================
   PROGRAMME PRINCIPAL
   ================================================== */
int main(void) {
    srand((unsigned int)time(NULL));

    /* --- Allocation dynamique du tableau de drones --- */
    Drone *essaim = (Drone*) malloc(N * sizeof(Drone));
    if (essaim == NULL) {
        fprintf(stderr, "Erreur : malloc a échoué\n");
        return 1;
    }

    genererDrones(essaim, N);

    int   id1, id2;
    float distMin;
    trouverPaireProche(essaim, N, &id1, &id2, &distMin);

    printf("=== ALERTE COLLISION ===\n");
    printf("Drone %d  <->  Drone %d\n", id1, id2);
    printf("Distance minimale : %.4f m\n", distMin);

    free(essaim); /* libérer la mémoire — toujours !
       essaim pointe maintenant vers de la mémoire libérée */
    return 0;
}