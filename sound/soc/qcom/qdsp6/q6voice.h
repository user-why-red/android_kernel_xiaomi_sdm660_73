/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_H
#define _Q6_VOICE_H

enum q6cvs_record_mode {
	Q6CVS_RECORD_OFF,
	Q6CVS_RECORD_UPLINK,
	Q6CVS_RECORD_DOWNLINK,
	Q6CVS_RECORD_BOTH,
};

enum q6voice_path_type {
	Q6VOICE_PATH_VOICE	= 0,
	/* TODO: Q6VOICE_PATH_VOIP	= 1, */
	/* TODO: Q6VOICE_PATH_VOLTE	= 2, */
	/* TODO: Q6VOICE_PATH_VOICE2	= 3, */
	/* TODO: Q6VOICE_PATH_QCHAT	= 4, */
	/* TODO: Q6VOICE_PATH_VOWLAN	= 5, */
	/* TODO: Q6VOICE_PATH_VOICEMMODE1	= 6, */
	/* TODO: Q6VOICE_PATH_VOICEMMODE2	= 7, */
	Q6VOICE_PATH_COUNT
};

struct q6voice;

struct q6voice *q6voice_create(struct device *dev);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

bool q6voice_get_tx_mute(struct q6voice *v, enum q6voice_path_type path);
void q6voice_set_tx_mute(struct q6voice *v, enum q6voice_path_type path,
			 bool mute);

enum q6cvs_record_mode q6voice_get_record_mode(struct q6voice *v,
					       enum q6voice_path_type path);
void q6voice_set_record_mode(struct q6voice *v, enum q6voice_path_type path,
			     enum q6cvs_record_mode mode);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture);
void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index);

#endif /*_Q6_VOICE_H */
