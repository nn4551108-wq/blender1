#ifndef __BKE_SURF_TRIMTESS_H__
#define __BKE_SURF_TRIMTESS_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Surface tessellation and trimming utilities */

struct Nurb;
struct DispList;

/* Does not traverse nu's linked list. Fills dl with a mesh corresponding to
 * the single surface nu, performing trim if necessary.
 */
void BKE_nurb_make_displist(struct Nurb *nu, struct DispList *dl);

#ifdef __cplusplus
}
#endif

#endif /* __BKE_SURF_TRIMTESS_H__ */
