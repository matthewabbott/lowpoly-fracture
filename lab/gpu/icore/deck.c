// deck.c: test_ihub.c's deck on rubble (2,800 boxes and balls under a 1,008 t deck, a 1.7 t load) on the core, for
// families.c; a unit of its own, so the test's statics stay beside the test harness's names
#include "test_ihub.c"

const char* lp_testFilter = NULL;
int lp_testKinds = 0;
bool lp_testListing = false;
void lpRecordTest( const char* name, int kind )
{
	(void)name, (void)kind;
}

void DeckTicks( int ticks )
{
	HubDeck( false, NULL, ticks );
}
