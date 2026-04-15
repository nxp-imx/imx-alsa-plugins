asound_module_pcm_dcFilter_LTLIBRARIES = libasound_module_pcm_dcFilter.la

asound_module_pcm_dcFilterdir = @ALSA_PLUGIN_DIR@

AM_CFLAGS = -Wall -g @ALSA_CFLAGS@
AM_LDFLAGS = -module -avoid-version -export-dynamic -no-undefined $(LDFLAGS_NOUNDEFINED)

libasound_module_pcm_dcFilter_la_SOURCES = dcfilter.c
libasound_module_pcm_dcFilter_la_LIBADD = @ALSA_LIBS@ -lstdc++ -lm

install-data-hook:
	mkdir -p $(DESTDIR)@ALSA_PLUGIN_DIR@
	rm -f $(DESTDIR)@ALSA_PLUGIN_DIR@/libasound_module_pcm_dcFilter_*.so
	$(LN_S) libasound_module_pcm_dcFilter.so $(DESTDIR)@ALSA_PLUGIN_DIR@/libasound_module_pcm_dcFilter_fast.so

uninstall-hook:
	rm -f $(DESTDIR)@ALSA_PLUGIN_DIR@/libasound_module_pcm_dcFilter_*.so
