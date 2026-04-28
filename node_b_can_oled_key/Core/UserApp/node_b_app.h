#ifndef __NODE_B_APP_H
#define __NODE_B_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize the B-node application layer. */
void NodeB_AppInit(void);

/* Run the B-node main-loop tasks. */
void NodeB_Process(void);

#ifdef __cplusplus
}
#endif

#endif
