/* Headless test runner: loads the core, drives scripted input, checks
 * save-state determinism, and writes the last frame to frame.ppm.
 * usage: harness core.so rom frames [osk_frame_out.ppm] */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libretro.h"

static const void *last_frame; static unsigned fw, fh; static size_t fpitch;
static long audio_frames; static int16_t peak; static unsigned long long ahash, vhash;
static int ptr_x, ptr_y, ptr_down; static unsigned joy[4];
static retro_keyboard_event_t kb;
static int audio_capture; static FILE *wav;

static bool env(unsigned cmd, void *data) {
	switch(cmd) {
	case RETRO_ENVIRONMENT_SET_PIXEL_FORMAT: return true;
	case RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY: *(const char **)data = "/tmp/vvtest"; return true;
	case RETRO_ENVIRONMENT_SET_KEYBOARD_CALLBACK: kb = ((struct retro_keyboard_callback *)data)->callback; return true;
	case RETRO_ENVIRONMENT_SET_GEOMETRY: return true;
	case RETRO_ENVIRONMENT_SHUTDOWN: printf("shutdown requested\n"); return true;
	case RETRO_ENVIRONMENT_GET_VARIABLE: {
		struct retro_variable *v = data;
		if(!strcmp(v->key, "varvara_multiplayer")) { v->value = "enabled"; return true; }
		return false;
	}
	}
	return false;
}
static void video(const void *d, unsigned w, unsigned h, size_t p) {
	unsigned y, x;
	last_frame = d; fw = w; fh = h; fpitch = p;
	for(y = 0; y < h; y++) for(x = 0; x < w; x++)
		vhash = vhash * 1099511628211ULL ^ ((const unsigned *)((const char *)d + y * p))[x];
}
static size_t audio(const int16_t *d, size_t n) {
	size_t i;
	for(i = 0; i < n * 2; i++) { if(abs(d[i]) > peak) peak = (int16_t)abs(d[i]); ahash = ahash * 1099511628211ULL ^ (unsigned short)d[i]; }
	if(audio_capture) { if(!wav) wav = fopen(getenv("WAV"), "wb"); fwrite(d, 4, n, wav); }
	audio_frames += n; return n;
}
static void poll(void) {}
static int16_t state(unsigned port, unsigned device, unsigned idx, unsigned id) {
	(void)idx;
	if(device == RETRO_DEVICE_JOYPAD) return port < 4 ? (joy[port] >> id) & 1 : 0;
	if(device == RETRO_DEVICE_POINTER && port == 0) return id == 0 ? ptr_x : id == 1 ? ptr_y : ptr_down;
	return 0;
}
static void dump(const char *name) {
	FILE *f = fopen(name, "wb"); unsigned x, y;
	fprintf(f, "P6 %u %u 255\n", fw, fh);
	for(y = 0; y < fh; y++) for(x = 0; x < fw; x++) {
		unsigned px = ((const unsigned *)((const char *)last_frame + y * fpitch))[x];
		fputc(px >> 16 & 255, f); fputc(px >> 8 & 255, f); fputc(px & 255, f);
	}
	fclose(f);
}

int main(int argc, char **argv) {
	void *h = dlopen(argv[1], RTLD_NOW);
	int frames = argc > 3 ? atoi(argv[3]) : 10, i;
	struct retro_game_info gi = {0};
	struct retro_system_av_info av;
	if(!h) { printf("%s\n", dlerror()); return 1; }
#define S(n) typeof(n) *p_##n = dlsym(h, #n)
	S(retro_set_environment); S(retro_set_video_refresh); S(retro_set_audio_sample_batch);
	S(retro_set_input_poll); S(retro_set_input_state); S(retro_init); S(retro_load_game);
	S(retro_run); S(retro_get_system_av_info); S(retro_unload_game);
	S(retro_serialize_size); S(retro_serialize); S(retro_unserialize);
	p_retro_set_environment(env); p_retro_set_video_refresh(video); p_retro_set_audio_sample_batch(audio);
	p_retro_set_input_poll(poll); p_retro_set_input_state(state); p_retro_init();
	gi.path = argv[2];
	if(!p_retro_load_game(&gi)) { printf("load failed\n"); return 1; }
	p_retro_get_system_av_info(&av);
	printf("av %ux%u fps %.0f sr %.0f\n", av.geometry.base_width, av.geometry.base_height, av.timing.fps, av.timing.sample_rate);
	for(i = 0; i < frames; i++) {
		switch(i) {
		case 3: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_A; break;              /* P1 A */
		case 4: joy[0] = 0; if(kb) kb(true, 'x', 'x', 0); break;            /* typed key */
		case 5: ptr_x = 0; ptr_y = 0; ptr_down = 1; break;                   /* touch */
		case 6: ptr_down = 0; break;
		case 7: joy[1] = 1 << RETRO_DEVICE_ID_JOYPAD_B; break;              /* P2 B */
		case 8: joy[1] = 0; break;
		case 10: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_L3; break;            /* open OSK */
		case 11: joy[0] = 0; break;
		case 12: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_A; break;             /* types ` */
		case 13: joy[0] = 0; break;
		case 14: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_DOWN; break;          /* move to q */
		case 15: joy[0] = 0; break;
		case 16: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_Y; break;             /* shift */
		case 17: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_A; break;             /* types Q */
		case 18: joy[0] = 0; break;
		case 22: joy[0] = 1 << RETRO_DEVICE_ID_JOYPAD_L3; break;            /* close OSK */
		case 23: joy[0] = 0; break;
		}
		if(getenv("KEYS") && i >= 30 && (i - 30) % 20 == 0 && (size_t)((i - 30) / 20) < strlen(getenv("KEYS")) && kb) {
			char c = getenv("KEYS")[(i - 30) / 20];
			kb(true, (unsigned)c, (unsigned)c, 0);
		}
		if(getenv("WAV")) audio_capture = 1;
		p_retro_run();
		if(i == 21 && argc > 4) dump(argv[4]);
	}
	audio_capture = 0; if(wav) fclose(wav);
	printf("frames %d audio_frames %ld peak %d\n", frames, audio_frames, peak);
	dump("frame.ppm");

	/* save-state round trip: save, run 30, load, run 30, compare output */
	{
		size_t sz = p_retro_serialize_size();
		void *st = malloc(sz);
		unsigned long long va, aa;
		int ok = p_retro_serialize(st, sz);
		vhash = ahash = 0;
		for(i = 0; i < 30; i++) p_retro_run();
		va = vhash; aa = ahash;
		ok = ok && p_retro_unserialize(st, sz);
		vhash = ahash = 0;
		for(i = 0; i < 30; i++) p_retro_run();
		printf("savestate size %zu ok %d video %s audio %s\n", sz, ok,
			va == vhash ? "MATCH" : "DIFF", aa == ahash ? "MATCH" : "DIFF");
		free(st);
	}
	p_retro_unload_game();
	return 0;
}
